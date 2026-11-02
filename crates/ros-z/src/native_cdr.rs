//! Composable native CDR fields. Foreign types keep checked, alignment-preserving
//! Serde bridges through internal field helpers.
use crate::message::{CDR_HEADER_LE, CdrEncodeError, CdrError, Message, WireDecoder, WireEncoder};
use byteorder::LittleEndian;
use ros_z_cdr::{CdrBuffer, CdrReader, CdrWriter, ZBufWriter};
use std::marker::PhantomData;
use zenoh_buffers::{ZBuf, ZSlice};

/// Native message codec; nested fields share one CDR alignment origin.
pub struct CdrCodec<T>(PhantomData<T>);

pub(crate) fn write_len<B: CdrBuffer>(
    writer: &mut CdrWriter<'_, LittleEndian, B>,
    len: usize,
) -> ros_z_cdr::Result<()> {
    writer.write_u32(
        u32::try_from(len).map_err(|_| ros_z_cdr::Error::LengthOverflow {
            kind: "sequence",
            len,
        })?,
    );
    Ok(())
}

impl<T: Message> WireEncoder for CdrCodec<T> {
    type Input<'a> = &'a T;
    type Error = CdrEncodeError;
    fn serialize_to_zbuf(input: &T) -> Result<ZBuf, Self::Error> {
        Self::serialize_to_zbuf_with_hint(input, 256)
    }
    fn serialize_to_zbuf_with_hint(input: &T, capacity: usize) -> Result<ZBuf, Self::Error> {
        let mut buffer = ZBufWriter::with_capacity(capacity);
        buffer.extend_from_slice(&CDR_HEADER_LE);
        input.encode_cdr(&mut CdrWriter::new(&mut buffer))?;
        Ok(buffer.into_zbuf())
    }
    fn serialize_to_buf(input: &T, buffer: &mut Vec<u8>) -> Result<(), Self::Error> {
        buffer.clear();
        buffer.extend_from_slice(&CDR_HEADER_LE);
        input.encode_cdr(&mut CdrWriter::new(buffer))?;
        Ok(())
    }
}

impl<T: Message> CdrCodec<T> {
    fn decode(mut reader: CdrReader<'_, LittleEndian>) -> Result<T, CdrError> {
        let mut header = [0; 4];
        reader.read_into(&mut header)?;
        if header[..2] != CDR_HEADER_LE[..2] {
            return Err(ros_z_cdr::Error::Custom("expected CDR_LE encapsulation".into()).into());
        }
        reader.reset_origin();
        Ok(T::decode_cdr(&mut reader)?)
    }
}

impl<T: Message> WireDecoder for CdrCodec<T> {
    type Input<'a> = &'a [u8];
    type Output = T;
    type Error = CdrError;
    fn deserialize(input: &[u8]) -> Result<T, Self::Error> {
        Self::decode(CdrReader::new(input))
    }
    fn deserialize_payload(payload: &zenoh::bytes::ZBytes) -> Result<Self::Output, Self::Error>
    where
        for<'a> &'a [u8]: Into<Self::Input<'a>>,
    {
        let buffer: ZBuf = payload.clone().into();
        Self::decode(CdrReader::from_zbuf(&buffer)?)
    }
}

impl crate::schema::MessageSchema for ZSlice {
    fn build_schema(
        builder: &mut crate::schema::SchemaBuilder,
    ) -> Result<ros_z_schema::TypeDef, ros_z_schema::SchemaError> {
        <Vec<u8> as crate::schema::MessageSchema>::build_schema(builder)
    }
}
impl Message for ZSlice {
    type Codec = CdrCodec<Self>;
    fn type_name() -> String {
        "ZSlice".into()
    }
    fn encode_cdr<B: CdrBuffer>(
        &self,
        writer: &mut CdrWriter<'_, LittleEndian, B>,
    ) -> ros_z_cdr::Result<()> {
        writer.write_u32(u32::try_from(self.len()).map_err(|_| {
            ros_z_cdr::Error::LengthOverflow {
                kind: "bytes",
                len: self.len(),
            }
        })?);
        writer.buffer_mut().append_zbuf(&ZBuf::from(self.clone()));
        Ok(())
    }
    fn decode_cdr(reader: &mut CdrReader<'_, LittleEndian>) -> ros_z_cdr::Result<Self> {
        let len = reader.read_sequence_length()?;
        reader.read_zslice(len)
    }
}
