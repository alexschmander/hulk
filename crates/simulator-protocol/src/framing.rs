//! u32 big-endian byte lengths. Reject the advertised size before allocating.
use serde::{Serialize, de::DeserializeOwned};
use std::io::{self, Read, Write};

pub const MAX_HELLO: usize = 16 * 1024;
pub const MAX_COMMAND: usize = 32 * 1024;
pub const MAX_VIEW: usize = 2 * 1024 * 1024;
pub const MAX_TICK: usize = 256 * 1024;

pub fn read(reader: &mut impl Read, buffer: &mut Vec<u8>, limit: usize) -> io::Result<()> {
    let mut prefix = [0; 4];
    reader.read_exact(&mut prefix)?;
    let len = u32::from_be_bytes(prefix) as usize;
    if !(1..=limit).contains(&len) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Invalid frame length",
        ));
    }
    buffer.resize(len, 0);
    reader.read_exact(buffer)
}

pub fn write(writer: &mut impl Write, bytes: &[u8], limit: usize) -> io::Result<()> {
    if bytes.is_empty() || bytes.len() > limit || bytes.len() > u32::MAX as usize {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Invalid frame length",
        ));
    }
    writer.write_all(&(bytes.len() as u32).to_be_bytes())?;
    writer.write_all(bytes)
}

pub fn receive<T: DeserializeOwned>(reader: &mut impl Read, limit: usize) -> io::Result<T> {
    let mut bytes = Vec::new();
    read(reader, &mut bytes, limit)?;
    Ok(serde_json::from_slice(&bytes)?)
}

pub fn send(writer: &mut impl Write, value: &impl Serialize, limit: usize) -> io::Result<()> {
    write(writer, &serde_json::to_vec(value)?, limit)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_and_exact() {
        let mut bytes = Vec::new();
        send(&mut bytes, &73, 2).unwrap();
        assert_eq!(bytes, b"\0\0\0\x0273");
        assert_eq!(receive::<u32>(&mut &bytes[..], 2).unwrap(), 73);
        for bad in [&bytes[..5], &[0, 0, 0, 0], &[0xff; 4]] {
            assert!(read(&mut &bad[..], &mut Vec::new(), 2).is_err());
        }
        assert!(write(&mut bytes, b"abc", 2).is_err());
    }
}
