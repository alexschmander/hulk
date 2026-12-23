use super::*;
use std::io::Write;
use std::process::{Child, ChildStdout, Command, Stdio};
use std::thread::{self, JoinHandle};

pub(super) struct Worker {
    child: Option<Child>,
    pixels: Vec<u8>,
    loading: Option<JoinHandle<Result<ChildStdout>>>,
}
impl Worker {
    pub(super) fn new(path: &Path, calibration: &Path, gain: f32) -> Result<Self> {
        let python = std::env::var_os("SIMULATOR_NYX_PYTHON").unwrap_or_else(|| "python3".into());
        let child = Command::new(python)
            .args(["-c", include_str!("../../../nyx_worker.py")])
            .arg(path)
            .arg(calibration)
            .arg(gain.to_string())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .wrap_err("Starting Nyx. Set SIMULATOR_NYX_PYTHON to the synth interpreter")?;
        let mut worker = Self {
            child: Some(child),
            pixels: Vec::new(),
            loading: None,
        };
        let mut ready = [0; 1];
        worker
            .child
            .as_mut()
            .unwrap()
            .stdout
            .as_mut()
            .unwrap()
            .read_exact(&mut ready)
            .wrap_err("Nyx startup failed. Check PYTHONPATH and SIMULATOR_NYX_PYTHON")?;
        ensure!(ready == [1], "Unexpected Nyx startup response");
        Ok(worker)
    }

    pub(super) fn draw(
        &mut self,
        queue: &wgpu::Queue,
        camera: &CameraPod,
        texture: &wgpu::Texture,
    ) -> Result<bool> {
        let child = self.child.as_mut().unwrap();
        if self.loading.as_ref().is_some_and(|job| !job.is_finished()) {
            return Ok(false);
        }
        if let Some(job) = self.loading.take() {
            child.stdout = Some(
                job.join()
                    .map_err(|_| color_eyre::eyre::eyre!("Nyx load thread panicked"))??,
            );
        }
        let pose = camera.view.inverse();
        let field = |v: Vec4| [v.x, -v.z, v.y];
        let fov = (2. * camera.proj.y_axis.y.recip().atan()).to_degrees();
        let request = (
            texture.width(),
            texture.height(),
            fov,
            field(pose.w_axis),
            field(pose.w_axis - pose.z_axis),
            field(pose.y_axis),
        );
        let input = child.stdin.as_mut().unwrap();
        serde_json::to_writer(&mut *input, &request)?;
        writeln!(input)?;
        let mut status = [0];
        let output = child.stdout.as_mut().unwrap();
        output
            .read_exact(&mut status)
            .wrap_err("Nyx worker stopped")?;
        if status == *b"L" {
            // SDK scene uploads take seconds. Never block the UI during one.
            let mut output = child.stdout.take().unwrap();
            self.loading = Some(thread::spawn(move || {
                output
                    .read_exact(&mut status)
                    .wrap_err("Nyx failed to load scene")?;
                ensure!(status == *b"R", "Invalid Nyx load response");
                Ok(output)
            }));
            return Ok(false);
        }
        ensure!(status == *b"F", "Invalid Nyx frame response");
        self.pixels
            .resize((texture.width() * texture.height() * 4) as usize, 0);
        output
            .read_exact(&mut self.pixels)
            .wrap_err("Nyx frame failed. See the worker error in the Twix log")?;
        queue.write_texture(
            texture.as_image_copy(),
            &self.pixels,
            wgpu::TexelCopyBufferLayout {
                bytes_per_row: Some(texture.width() * 4),
                ..default()
            },
            texture.size(),
        );
        Ok(true)
    }
}
impl Drop for Worker {
    fn drop(&mut self) {
        // The worker removes its temporary PLY on EOF. Reap it off the UI thread.
        let mut child = self.child.take().unwrap();
        drop(child.stdin.take());
        thread::spawn(move || {
            let _ = child.wait();
        });
    }
}
