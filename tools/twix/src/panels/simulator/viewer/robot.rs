use bevy::prelude::Mesh;
use simulator_ui::robot_mesh::load_binary_stl;

// Only the standalone viewer embeds these assets. Local simulation reads the
// meshes alongside the MuJoCo model from its configured asset directory.
pub(super) fn pickable_robot_mesh(filename: &str) -> Result<Mesh, String> {
    macro_rules! embedded_meshes {
        ($($name:literal),+ $(,)?) => {
            match filename {
                $($name => load_binary_stl(include_bytes!(concat!(
                    "../../../../../simulate/assets/meshes/", $name
                ))),)+
                _ => Err(format!("No embedded K1 mesh for {filename}")),
            }
        };
    }
    embedded_meshes!(
        "Trunk.STL",
        "K1logo.STL",
        "Head_1.STL",
        "Head_2.STL",
        "Left_Arm_1.STL",
        "Left_Arm_2.STL",
        "Left_Arm_3.STL",
        "Left_Arm_4.STL",
        "Right_Arm_1.STL",
        "Right_Arm_2.STL",
        "Right_Arm_3.STL",
        "Right_Arm_4.STL",
        "Left_Hip_Pitch.STL",
        "Left_Hip_Roll.STL",
        "Left_Hip_Yaw.STL",
        "Left_Shank.STL",
        "Left_Ankle_Cross.STL",
        "Left_Foot.STL",
        "Right_Hip_Pitch.STL",
        "Right_Hip_Roll.STL",
        "Right_Hip_Yaw.STL",
        "Right_Shank.STL",
        "Right_Ankle_Cross.STL",
        "Right_Foot.STL",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_meshes_match_the_protocol() {
        for link in simulator_protocol::scene::LINKS {
            let mesh = pickable_robot_mesh(link.mesh).unwrap();
            assert!(mesh.count_vertices() > 0, "{}", link.mesh);
        }
    }
}
