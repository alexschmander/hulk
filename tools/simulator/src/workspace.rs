//! All remote I/O uses the repository workspace transport. Only operations
//! that install code sync the checkout. Control requests never sync sources.
use super::{BASE, Manager, Report, Scenario, token};
use eyre::{Result, WrapErr, bail, ensure, eyre};
use serde::de::DeserializeOwned;
use serde_json::{Value, json};
use std::{
    collections::BTreeSet,
    fs::{self, File},
    io::{BufRead, BufReader, Write},
    path::{Component, Path, PathBuf},
    process::{Command, Stdio},
    thread,
};

fn check_target(value: &str) -> Result<()> {
    let (login, path) = value
        .split_once(':')
        .ok_or_else(|| eyre!("Expected user@host:dedicated/path"))?;
    ensure!(
        !login.is_empty()
            && !login.starts_with('-')
            && !login.chars().any(char::is_whitespace)
            && !path.starts_with([':', '~'])
            && !path.contains(['\n', '\r'])
            && Path::new(path.trim())
                .components()
                .any(|c| matches!(c, Component::Normal(_)))
            && !Path::new(path)
                .components()
                .any(|c| matches!(c, Component::ParentDir)),
        "Expected user@host:path to a dedicated workspace"
    );
    Ok(())
}

pub(super) struct Archive(pub PathBuf);
impl Drop for Archive {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
        if let Some(dir) = self.0.parent() {
            let _ = fs::remove_dir(dir);
        }
    }
}

impl Manager {
    pub(super) fn remote(&self) -> Result<&str> {
        let value = self.workspaces.remote.as_deref().ok_or_else(|| {
            eyre!("Set REMOTE_WORKSPACE, .REMOTE_WORKSPACE or --remote user@host:path")
        })?;
        check_target(value)?;
        Ok(value)
    }

    pub(super) fn validate_groups(&self, groups: BTreeSet<&str>) -> Result<()> {
        let mut paths = BTreeSet::from([self.remote()?]);
        for (group, workspace) in &self.workspaces.workers {
            ensure!(
                groups.contains(group.as_str()),
                "Unknown assignment {group}"
            );
            check_target(workspace)?;
            ensure!(
                paths.insert(workspace),
                "Use a separate workspace for each compute host"
            );
        }
        ensure!(
            groups.len() <= self.workspaces.workers.len() + 1,
            "Set --worker HOST=user@host:path for each additional host"
        );
        Ok(())
    }

    pub(super) fn archive(&self, run: &str) -> Archive {
        Archive(self.root.join(BASE).join(run).join("robot.tar"))
    }

    fn execute<T: DeserializeOwned>(
        &self,
        remote: &str,
        action: &str,
        options: &[&str],
        input: Option<&Value>,
        archive: Option<&Archive>,
    ) -> Result<T> {
        let mut cmd = Command::new(self.root.join("scripts/remote_workspace"));
        cmd.current_dir(&self.root)
            .args(["--quiet", "--remote", remote]);
        if !matches!(action, "start" | "stage" | "join" | "unpack") {
            cmd.arg("--no-sync");
        }
        if let (Some(file), Some(_)) = (archive, input) {
            cmd.arg("--return-file")
                .arg(file.0.strip_prefix(&self.root)?);
        }
        // SSH must keep JSON on stdout and progress on stderr. A remote
        // PTY would merge the two, so pass the caller's color mode explicitly.
        if matches!(action, "start" | "stage") {
            cmd.arg("env")
                .arg(format!("CARGO_TERM_COLOR={}", self.cargo_color));
        }
        cmd.args(["tools/simulator/host", action]).args(options);
        if action == "candidates"
            && let Some(run) = input.and_then(|v| v["run"].as_str())
        {
            cmd.arg(run);
        }
        if matches!(action, "start" | "stage")
            && let Some(package) = &self.workspaces.package
        {
            cmd.arg(package);
        }
        let stdin = if input.is_some() {
            Stdio::piped()
        } else {
            File::open(&archive.unwrap().0)?.into()
        };
        let mut child = cmd
            .stdin(stdin)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .wrap_err("Starting scripts/remote_workspace")?;
        let stderr = child.stderr.take().unwrap();
        let mut last = String::new();
        let output = thread::scope(|scope| {
            scope.spawn(|| {
                for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                    self.log(line.clone());
                    last = line;
                }
            });
            if let Some(input) = input {
                let mut pipe = child.stdin.take().unwrap();
                scope.spawn(move || {
                    let _ = pipe.write_all(input.to_string().as_bytes());
                });
            }
            child.wait_with_output()
        })?;
        if output.status.code() == Some(72) {
            bail!(
                "Remote workspace {remote} does not exist or is inaccessible. Check the path and run ./simulator start to create the workspace and start a match"
            );
        }
        if output.status.code() == Some(127) && matches!(action, "status" | "previous" | "stop") {
            bail!(
                "No simulator manager in {remote}. Check the path and run ./simulator start to install it"
            );
        }
        if !output.status.success() {
            let code = output
                .status
                .code()
                .map_or_else(|| output.status.to_string(), |n| format!("exit {n}"));
            bail!("Workspace {action} failed on {remote} ({code}) {last}");
        }
        serde_json::from_slice(&output.stdout)
            .wrap_err_with(|| format!("Invalid {action} response from {remote}"))
    }

    pub(super) fn request<T: DeserializeOwned>(
        &self,
        remote: &str,
        action: &str,
        request: Value,
        archive: Option<&Archive>,
    ) -> Result<T> {
        self.execute(remote, action, &[], Some(&request), archive)
    }

    pub(super) fn transfer(
        &self,
        remote: &str,
        action: &str,
        args: &[&str],
        archive: &Archive,
    ) -> Result<()> {
        self.execute::<Value>(remote, action, args, None, Some(archive))?;
        Ok(())
    }

    pub(super) fn control(&self, action: &str, session: Option<&str>) -> Result<Report> {
        self.request(self.remote()?, action, json!({"session":session}), None)
    }

    pub(super) fn launch(&self, scenario: &Scenario, session: Option<&str>) -> Result<Report> {
        scenario.validate()?;
        self.validate_groups(scenario.placement.keys().map(String::as_str).collect())?;
        let primary = self.remote()?;
        let workers = &self.workspaces.workers;
        let run = token();
        let start = json!({
            "run": run,
            "session": session,
            "scenario": scenario,
            "restart": session.is_some(),
            "package": self.workspaces.package,
            "workers": workers.keys().collect::<Vec<_>>(),
        });
        self.log("Synchronizing the server workspace");
        if workers.is_empty() {
            return self.request(primary, "start", start, None);
        }
        let archive = self.archive(&run);
        let result = (|| {
            let boot: Report = self.request(primary, "start", start, Some(&archive))?;
            let server = boot.server.ok_or_else(|| eyre!("Missing server address"))?;
            for (name, workspace) in workers {
                self.log(format!("Deploying the reference stack to {name}"));
                self.transfer(workspace, "join", &[&run, name, &server], &archive)?;
            }
            self.request(
                primary,
                "ready",
                json!({"run":run,"session":boot.session}),
                None,
            )
        })();
        // An archive transfer can fail before the new session ID is returned.
        // The host checks the launch token before stopping anything.
        if result.is_err()
            && let Err(error) = self.request::<Value>(primary, "abort", json!({"run":run}), None)
        {
            self.log(format!("Could not verify cleanup. Check status. {error}"));
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Workspaces;

    #[test]
    fn relative_workspace_names_resolve_from_the_checkout() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(
            dir.path().join(".REMOTE_WORKSPACE"),
            "remote-compiler:hulk-simulator\n",
        )
        .unwrap();
        assert_eq!(
            crate::workspace_file(dir.path()).as_deref(),
            Some("remote-compiler:hulk-simulator")
        );
        assert!(check_target("remote-compiler:hulk-simulator").is_ok());
        assert!(check_target("user@host:my workspaces/match one").is_ok());
        for target in [
            "host:/",
            "host:.",
            "host:..",
            "host:~",
            "host:folder/../repo",
            "-x:path",
            "host::module",
        ] {
            assert!(check_target(target).is_err(), "{target}");
        }
    }

    #[test]
    fn every_extra_group_needs_a_distinct_workspace() {
        let mut manager = Manager::new(
            PathBuf::new(),
            Workspaces {
                remote: Some("sim:server".into()),
                ..Default::default()
            },
            |_| {},
        );
        let groups = BTreeSet::from(["home", "away"]);
        assert!(manager.validate_groups(groups.clone()).is_err());
        manager
            .workspaces
            .workers
            .insert("away".into(), "sim:server".into());
        assert!(manager.validate_groups(groups.clone()).is_err());
        manager
            .workspaces
            .workers
            .insert("away".into(), "sim:workers".into());
        assert!(manager.validate_groups(groups).is_ok());
    }
}
