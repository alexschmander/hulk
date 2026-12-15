use bevy::{asset::RenderAssetUsages, mesh::PrimitiveTopology, prelude::*};

pub(super) fn pickable_robot_mesh(filename: &str) -> Result<Mesh, String> {
    let bytes: &[u8] = match filename {
        "Trunk.STL" => include_bytes!("../../../../../simulate/assets/meshes/Trunk.STL"),
        "K1logo.STL" => include_bytes!("../../../../../simulate/assets/meshes/K1logo.STL"),
        "Head_1.STL" => include_bytes!("../../../../../simulate/assets/meshes/Head_1.STL"),
        "Head_2.STL" => include_bytes!("../../../../../simulate/assets/meshes/Head_2.STL"),
        "Left_Arm_1.STL" => include_bytes!("../../../../../simulate/assets/meshes/Left_Arm_1.STL"),
        "Left_Arm_2.STL" => include_bytes!("../../../../../simulate/assets/meshes/Left_Arm_2.STL"),
        "Left_Arm_3.STL" => include_bytes!("../../../../../simulate/assets/meshes/Left_Arm_3.STL"),
        "Left_Arm_4.STL" => include_bytes!("../../../../../simulate/assets/meshes/Left_Arm_4.STL"),
        "Right_Arm_1.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Arm_1.STL")
        }
        "Right_Arm_2.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Arm_2.STL")
        }
        "Right_Arm_3.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Arm_3.STL")
        }
        "Right_Arm_4.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Arm_4.STL")
        }
        "Left_Hip_Pitch.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Left_Hip_Pitch.STL")
        }
        "Left_Hip_Roll.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Left_Hip_Roll.STL")
        }
        "Left_Hip_Yaw.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Left_Hip_Yaw.STL")
        }
        "Left_Shank.STL" => include_bytes!("../../../../../simulate/assets/meshes/Left_Shank.STL"),
        "Left_Ankle_Cross.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Left_Ankle_Cross.STL")
        }
        "Left_Foot.STL" => include_bytes!("../../../../../simulate/assets/meshes/Left_Foot.STL"),
        "Right_Hip_Pitch.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Hip_Pitch.STL")
        }
        "Right_Hip_Roll.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Hip_Roll.STL")
        }
        "Right_Hip_Yaw.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Hip_Yaw.STL")
        }
        "Right_Shank.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Shank.STL")
        }
        "Right_Ankle_Cross.STL" => {
            include_bytes!("../../../../../simulate/assets/meshes/Right_Ankle_Cross.STL")
        }
        "Right_Foot.STL" => include_bytes!("../../../../../simulate/assets/meshes/Right_Foot.STL"),
        _ => return Err(format!("No embedded K1 mesh for {filename}")),
    };
    load_binary_stl(bytes)
}

fn convert_point([x, y, z]: [f32; 3]) -> Vec3 {
    Vec3::new(x, z, -y)
}

fn load_binary_stl(bytes: &[u8]) -> Result<Mesh, String> {
    if bytes.len() < 84 {
        return Err("file is too short to be a binary STL".to_string());
    }

    let triangle_count =
        u32::from_le_bytes(bytes[80..84].try_into().expect("slice has length 4")) as usize;
    let expected_len = 84 + triangle_count * 50;
    if bytes.len() < expected_len {
        return Err(format!(
            "expected at least {expected_len} bytes for {triangle_count} triangles, got {}",
            bytes.len()
        ));
    }

    let mut positions = Vec::with_capacity(triangle_count * 3);
    let mut normals = Vec::with_capacity(triangle_count * 3);
    let mut uvs = Vec::with_capacity(triangle_count * 3);
    let mut offset = 84;

    for _ in 0..triangle_count {
        let normal = convert_point(read_vec3(bytes, offset));
        offset += 12;

        let mut triangle = [Vec3::ZERO; 3];
        for vertex in &mut triangle {
            *vertex = convert_point(read_vec3(bytes, offset));
            offset += 12;
        }
        offset += 2;

        let normal = normal.try_normalize().unwrap_or_else(|| {
            (triangle[1] - triangle[0])
                .cross(triangle[2] - triangle[0])
                .normalize_or_zero()
        });

        positions.extend(triangle.map(|vertex| vertex.to_array()));
        normals.extend([normal.to_array(); 3]);
        uvs.extend([[0.0, 0.0]; 3]);
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    Ok(mesh)
}

fn read_vec3(bytes: &[u8], offset: usize) -> [f32; 3] {
    [
        read_f32(bytes, offset),
        read_f32(bytes, offset + 4),
        read_f32(bytes, offset + 8),
    ]
}

fn read_f32(bytes: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(
        bytes[offset..offset + 4]
            .try_into()
            .expect("slice has length 4"),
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
        assert!(load_binary_stl(&[]).is_err());
    }
}
