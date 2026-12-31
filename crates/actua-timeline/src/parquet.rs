// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Minimal, zero-dependency, pure-Rust Apache Parquet v1 writer (Apache-2.0).
//!
//! Writes spec-compliant Parquet files (`PAR1` header + uncompressed `PLAIN` DataPage v1 +
//! Thrift Compact Protocol `FileMetaData` + `u32` footer length + `PAR1` footer) readable by:
//! - `pyarrow.parquet.read_table()` / HuggingFace `datasets` / LeRobot v2 loaders
//! - Pure-stdlib Thrift Compact Protocol readers (e.g., `verify_dataset_export.py` & `actua.datasets`)
//!
//! Supports all column types required by LeRobot v2:
//! - `Int64` (`REQUIRED INT64`)
//! - `Float64` (`REQUIRED DOUBLE`)
//! - `Bool` (`REQUIRED BOOLEAN`, LSB-first bit-packed)
//! - `Utf8String` (`REQUIRED BYTE_ARRAY` with `ConvertedType::UTF8`)
//! - `ListFloat64` (standard 3-level Parquet `LIST`: `REQUIRED group (LIST) -> REPEATED list -> REQUIRED DOUBLE element`)

use std::fs;
use std::path::Path;

const PARQUET_MAGIC: &[u8; 4] = b"PAR1";

// Parquet Physical Types (`parquet.thrift`)
const TYPE_BOOLEAN: i32 = 0;
const TYPE_INT64: i32 = 2;
const TYPE_DOUBLE: i32 = 5;
const TYPE_BYTE_ARRAY: i32 = 6;

// Parquet Converted Types
const CONVERTED_UTF8: i32 = 0;
const CONVERTED_LIST: i32 = 3;

// Parquet FieldRepetitionType
const REP_REQUIRED: i32 = 0;
const REP_REPEATED: i32 = 2;

// Parquet Encoding
const ENC_PLAIN: i32 = 0;
const ENC_RLE: i32 = 3;

// Parquet CompressionCodec
const CODEC_UNCOMPRESSED: i32 = 0;

// Parquet PageType
const PAGE_DATA_PAGE: i32 = 0;

// Thrift Compact Protocol wire types
const CT_I32: u8 = 5;
const CT_I64: u8 = 6;
const CT_BINARY: u8 = 8;
const CT_LIST: u8 = 9;
const CT_STRUCT: u8 = 12;

/// Typed column payload for the pure-Rust Parquet v1 writer.
#[derive(Debug, Clone)]
pub enum ParquetColumn {
    Int64 { name: String, values: Vec<i64> },
    Float64 { name: String, values: Vec<f64> },
    Bool { name: String, values: Vec<bool> },
    Utf8String { name: String, values: Vec<String> },
    ListFloat64 { name: String, rows: Vec<Vec<f64>> },
}

impl ParquetColumn {
    pub fn name(&self) -> &str {
        match self {
            Self::Int64 { name, .. }
            | Self::Float64 { name, .. }
            | Self::Bool { name, .. }
            | Self::Utf8String { name, .. }
            | Self::ListFloat64 { name, .. } => name,
        }
    }

    pub fn row_count(&self) -> usize {
        match self {
            Self::Int64 { values, .. } => values.len(),
            Self::Float64 { values, .. } => values.len(),
            Self::Bool { values, .. } => values.len(),
            Self::Utf8String { values, .. } => values.len(),
            Self::ListFloat64 { rows, .. } => rows.len(),
        }
    }
}

/// Write a set of equally sized columns into a spec-compliant Apache Parquet v1 byte buffer.
pub fn write_parquet_bytes(columns: &[ParquetColumn]) -> Result<Vec<u8>, String> {
    if columns.is_empty() {
        return Err("cannot write Parquet table with zero columns".to_string());
    }
    let num_rows = columns[0].row_count();
    for col in columns.iter().skip(1) {
        if col.row_count() != num_rows {
            return Err(format!(
                "Parquet column '{}' row count ({}) != expected ({num_rows})",
                col.name(),
                col.row_count()
            ));
        }
    }
    if num_rows == 0 {
        return Err("cannot write Parquet table with zero rows".to_string());
    }

    let mut out = Vec::with_capacity(4096);
    out.extend_from_slice(PARQUET_MAGIC);

    let col_count_i32 = i32::try_from(columns.len())
        .map_err(|_| "Parquet column count exceeds i32::MAX".to_string())?;
    let mut schema_elems: Vec<Vec<u8>> = Vec::with_capacity(columns.len() * 3 + 1);
    schema_elems.push(encode_schema_element(
        "schema",
        None,
        None,
        Some(col_count_i32),
        None,
    ));

    let mut col_chunks: Vec<Vec<u8>> = Vec::with_capacity(columns.len());
    let mut total_byte_size: i64 = 0;

    for col in columns {
        let data_page_offset = out.len() as i64;
        let (phys_type, encodings, path_in_schema, num_values, page_payload) = match col {
            ParquetColumn::Int64 { name, values } => {
                schema_elems.push(encode_schema_element(
                    name,
                    Some(TYPE_INT64),
                    Some(REP_REQUIRED),
                    None,
                    None,
                ));
                let mut payload = Vec::with_capacity(values.len() * 8);
                for &v in values {
                    payload.extend_from_slice(&v.to_le_bytes());
                }
                (
                    TYPE_INT64,
                    vec![ENC_PLAIN],
                    vec![name.clone()],
                    values.len() as i64,
                    payload,
                )
            }
            ParquetColumn::Float64 { name, values } => {
                schema_elems.push(encode_schema_element(
                    name,
                    Some(TYPE_DOUBLE),
                    Some(REP_REQUIRED),
                    None,
                    None,
                ));
                let mut payload = Vec::with_capacity(values.len() * 8);
                for &v in values {
                    if !v.is_finite() {
                        return Err(format!("non-finite float64 in Parquet column '{name}'"));
                    }
                    payload.extend_from_slice(&v.to_le_bytes());
                }
                (
                    TYPE_DOUBLE,
                    vec![ENC_PLAIN],
                    vec![name.clone()],
                    values.len() as i64,
                    payload,
                )
            }
            ParquetColumn::Bool { name, values } => {
                schema_elems.push(encode_schema_element(
                    name,
                    Some(TYPE_BOOLEAN),
                    Some(REP_REQUIRED),
                    None,
                    None,
                ));
                let byte_len = values.len().div_ceil(8);
                let mut payload = vec![0u8; byte_len];
                for (i, &b) in values.iter().enumerate() {
                    if b {
                        payload[i / 8] |= 1u8 << (i % 8);
                    }
                }
                (
                    TYPE_BOOLEAN,
                    vec![ENC_PLAIN],
                    vec![name.clone()],
                    values.len() as i64,
                    payload,
                )
            }
            ParquetColumn::Utf8String { name, values } => {
                schema_elems.push(encode_schema_element(
                    name,
                    Some(TYPE_BYTE_ARRAY),
                    Some(REP_REQUIRED),
                    None,
                    Some(CONVERTED_UTF8),
                ));
                let mut payload = Vec::new();
                for s in values {
                    let b = s.as_bytes();
                    let b_len = u32::try_from(b.len()).map_err(|_| {
                        format!("Parquet string in column '{name}' exceeds u32::MAX bytes")
                    })?;
                    payload.extend_from_slice(&b_len.to_le_bytes());
                    payload.extend_from_slice(b);
                }
                (
                    TYPE_BYTE_ARRAY,
                    vec![ENC_PLAIN],
                    vec![name.clone()],
                    values.len() as i64,
                    payload,
                )
            }
            ParquetColumn::ListFloat64 { name, rows } => {
                // Standard Parquet 3-level LIST:
                //   REQUIRED group <name> (LIST) -> REPEATED group list -> REQUIRED DOUBLE element
                schema_elems.push(encode_schema_element(
                    name,
                    None,
                    Some(REP_REQUIRED),
                    Some(1),
                    Some(CONVERTED_LIST),
                ));
                schema_elems.push(encode_schema_element(
                    "list",
                    None,
                    Some(REP_REPEATED),
                    Some(1),
                    None,
                ));
                schema_elems.push(encode_schema_element(
                    "element",
                    Some(TYPE_DOUBLE),
                    Some(REP_REQUIRED),
                    None,
                    None,
                ));

                let mut rep_levels: Vec<u8> = Vec::new();
                let mut def_levels: Vec<u8> = Vec::new();
                let mut raw_vals: Vec<u8> = Vec::new();
                for row in rows {
                    if row.is_empty() {
                        rep_levels.push(0);
                        def_levels.push(0);
                    } else {
                        for (idx, &v) in row.iter().enumerate() {
                            if !v.is_finite() {
                                return Err(format!(
                                    "non-finite float64 in Parquet list column '{name}'"
                                ));
                            }
                            rep_levels.push(if idx == 0 { 0 } else { 1 });
                            def_levels.push(1);
                            raw_vals.extend_from_slice(&v.to_le_bytes());
                        }
                    }
                }
                let rep_rle = encode_rle_bitwidth1(&rep_levels);
                let def_rle = encode_rle_bitwidth1(&def_levels);
                let rep_len = u32::try_from(rep_rle.len()).map_err(|_| {
                    format!("Parquet rep_levels in '{name}' exceeds u32::MAX bytes")
                })?;
                let def_len = u32::try_from(def_rle.len()).map_err(|_| {
                    format!("Parquet def_levels in '{name}' exceeds u32::MAX bytes")
                })?;
                let mut payload =
                    Vec::with_capacity(4 + rep_rle.len() + 4 + def_rle.len() + raw_vals.len());
                payload.extend_from_slice(&rep_len.to_le_bytes());
                payload.extend_from_slice(&rep_rle);
                payload.extend_from_slice(&def_len.to_le_bytes());
                payload.extend_from_slice(&def_rle);
                payload.extend_from_slice(&raw_vals);

                (
                    TYPE_DOUBLE,
                    vec![ENC_RLE, ENC_PLAIN],
                    vec![name.clone(), "list".to_string(), "element".to_string()],
                    rep_levels.len() as i64,
                    payload,
                )
            }
        };

        let num_values_i32 = i32::try_from(num_values)
            .map_err(|_| "Parquet page num_values exceeds i32::MAX".to_string())?;
        let payload_len_i32 = i32::try_from(page_payload.len())
            .map_err(|_| "Parquet page payload exceeds i32::MAX bytes".to_string())?;
        let page_header = encode_data_page_header(num_values_i32, payload_len_i32);
        let chunk_total_size = (page_header.len() + page_payload.len()) as i64;
        out.extend_from_slice(&page_header);
        out.extend_from_slice(&page_payload);
        total_byte_size += chunk_total_size;

        col_chunks.push(encode_column_chunk(
            data_page_offset,
            phys_type,
            &encodings,
            &path_in_schema,
            num_values,
            chunk_total_size,
        ));
    }

    let row_group = encode_row_group(&col_chunks, total_byte_size, num_rows as i64);
    let footer = encode_file_metadata(&schema_elems, num_rows as i64, &[row_group]);
    let footer_len = u32::try_from(footer.len())
        .map_err(|_| "Parquet footer exceeds u32::MAX bytes".to_string())?;
    out.extend_from_slice(&footer);
    out.extend_from_slice(&footer_len.to_le_bytes());
    out.extend_from_slice(PARQUET_MAGIC);
    Ok(out)
}

/// Write a Parquet v1 file to disk, creating parent directories if needed.
pub fn write_parquet_file(path: &Path, columns: &[ParquetColumn]) -> Result<usize, String> {
    let bytes = write_parquet_bytes(columns)?;
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create dir '{}': {e}", parent.display()))?;
        }
    }
    fs::write(path, &bytes)
        .map_err(|e| format!("failed to write Parquet '{}': {e}", path.display()))?;
    Ok(bytes.len())
}

// ---------------------------------------------------------------------------
// RLE (bit_width = 1) encoder for Parquet DataPage v1 repetition/definition levels
// ---------------------------------------------------------------------------

fn encode_rle_bitwidth1(levels: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < levels.len() {
        let val = levels[i] & 1;
        let mut run_len = 1usize;
        while i + run_len < levels.len() && (levels[i + run_len] & 1) == val {
            run_len += 1;
        }
        // RLE header: (run_len << 1) | 0, followed by 1 byte value (bit_width = 1 -> 1 byte)
        write_varint(&mut out, (run_len as u64) << 1);
        out.push(val);
        i += run_len;
    }
    out
}

// ---------------------------------------------------------------------------
// Minimal Thrift Compact Protocol Encoders
// ---------------------------------------------------------------------------

fn write_varint(out: &mut Vec<u8>, mut v: u64) {
    loop {
        let mut b = (v & 0x7F) as u8;
        v >>= 7;
        if v != 0 {
            b |= 0x80;
            out.push(b);
        } else {
            out.push(b);
            break;
        }
    }
}

fn zigzag_i32(n: i32) -> u64 {
    (((n << 1) ^ (n >> 31)) as u32) as u64
}

fn zigzag_i64(n: i64) -> u64 {
    ((n << 1) ^ (n >> 63)) as u64
}

fn write_field_header(out: &mut Vec<u8>, fid: i16, prev_fid: &mut i16, ftype: u8) {
    let delta = fid - *prev_fid;
    if delta > 0 && delta <= 15 {
        out.push(((delta as u8) << 4) | (ftype & 0x0F));
    } else {
        out.push(ftype & 0x0F);
        write_varint(out, zigzag_i32(fid as i32));
    }
    *prev_fid = fid;
}

fn write_list_header(out: &mut Vec<u8>, len: usize, elem_type: u8) {
    if len < 15 {
        out.push(((len as u8) << 4) | (elem_type & 0x0F));
    } else {
        out.push(0xF0 | (elem_type & 0x0F));
        write_varint(out, len as u64);
    }
}

fn write_string(out: &mut Vec<u8>, s: &str) {
    let b = s.as_bytes();
    write_varint(out, b.len() as u64);
    out.extend_from_slice(b);
}

fn encode_schema_element(
    name: &str,
    phys_type: Option<i32>,
    repetition_type: Option<i32>,
    num_children: Option<i32>,
    converted_type: Option<i32>,
) -> Vec<u8> {
    let mut b = Vec::new();
    let mut prev = 0i16;
    if let Some(pt) = phys_type {
        write_field_header(&mut b, 1, &mut prev, CT_I32);
        write_varint(&mut b, zigzag_i32(pt));
    }
    if let Some(rt) = repetition_type {
        write_field_header(&mut b, 3, &mut prev, CT_I32);
        write_varint(&mut b, zigzag_i32(rt));
    }
    write_field_header(&mut b, 4, &mut prev, CT_BINARY);
    write_string(&mut b, name);
    if let Some(nc) = num_children {
        write_field_header(&mut b, 5, &mut prev, CT_I32);
        write_varint(&mut b, zigzag_i32(nc));
    }
    if let Some(ct) = converted_type {
        write_field_header(&mut b, 6, &mut prev, CT_I32);
        write_varint(&mut b, zigzag_i32(ct));
    }
    b.push(0); // STOP
    b
}

fn encode_data_page_header(num_values: i32, payload_len: i32) -> Vec<u8> {
    let mut dph = Vec::new();
    let mut prev_dph = 0i16;
    // field 1: num_values
    write_field_header(&mut dph, 1, &mut prev_dph, CT_I32);
    write_varint(&mut dph, zigzag_i32(num_values));
    // field 2: encoding = PLAIN
    write_field_header(&mut dph, 2, &mut prev_dph, CT_I32);
    write_varint(&mut dph, zigzag_i32(ENC_PLAIN));
    // field 3: definition_level_encoding = RLE
    write_field_header(&mut dph, 3, &mut prev_dph, CT_I32);
    write_varint(&mut dph, zigzag_i32(ENC_RLE));
    // field 4: repetition_level_encoding = RLE
    write_field_header(&mut dph, 4, &mut prev_dph, CT_I32);
    write_varint(&mut dph, zigzag_i32(ENC_RLE));
    dph.push(0); // STOP DataPageHeader

    let mut ph = Vec::new();
    let mut prev_ph = 0i16;
    // field 1: type = DATA_PAGE
    write_field_header(&mut ph, 1, &mut prev_ph, CT_I32);
    write_varint(&mut ph, zigzag_i32(PAGE_DATA_PAGE));
    // field 2: uncompressed_page_size
    write_field_header(&mut ph, 2, &mut prev_ph, CT_I32);
    write_varint(&mut ph, zigzag_i32(payload_len));
    // field 3: compressed_page_size
    write_field_header(&mut ph, 3, &mut prev_ph, CT_I32);
    write_varint(&mut ph, zigzag_i32(payload_len));
    // field 5: data_page_header
    write_field_header(&mut ph, 5, &mut prev_ph, CT_STRUCT);
    ph.extend_from_slice(&dph);
    ph.push(0); // STOP PageHeader
    ph
}

fn encode_column_chunk(
    data_page_offset: i64,
    phys_type: i32,
    encodings: &[i32],
    path_in_schema: &[String],
    num_values: i64,
    total_size: i64,
) -> Vec<u8> {
    let mut md = Vec::new();
    let mut prev_md = 0i16;
    // field 1: type
    write_field_header(&mut md, 1, &mut prev_md, CT_I32);
    write_varint(&mut md, zigzag_i32(phys_type));
    // field 2: encodings list<i32>
    write_field_header(&mut md, 2, &mut prev_md, CT_LIST);
    write_list_header(&mut md, encodings.len(), CT_I32);
    for &enc in encodings {
        write_varint(&mut md, zigzag_i32(enc));
    }
    // field 3: path_in_schema list<string>
    write_field_header(&mut md, 3, &mut prev_md, CT_LIST);
    write_list_header(&mut md, path_in_schema.len(), CT_BINARY);
    for p in path_in_schema {
        write_string(&mut md, p);
    }
    // field 4: codec = UNCOMPRESSED
    write_field_header(&mut md, 4, &mut prev_md, CT_I32);
    write_varint(&mut md, zigzag_i32(CODEC_UNCOMPRESSED));
    // field 5: num_values
    write_field_header(&mut md, 5, &mut prev_md, CT_I64);
    write_varint(&mut md, zigzag_i64(num_values));
    // field 6: total_uncompressed_size
    write_field_header(&mut md, 6, &mut prev_md, CT_I64);
    write_varint(&mut md, zigzag_i64(total_size));
    // field 7: total_compressed_size
    write_field_header(&mut md, 7, &mut prev_md, CT_I64);
    write_varint(&mut md, zigzag_i64(total_size));
    // field 9: data_page_offset
    write_field_header(&mut md, 9, &mut prev_md, CT_I64);
    write_varint(&mut md, zigzag_i64(data_page_offset));
    md.push(0); // STOP ColumnMetaData

    let mut cc = Vec::new();
    let mut prev_cc = 0i16;
    // field 2: file_offset
    write_field_header(&mut cc, 2, &mut prev_cc, CT_I64);
    write_varint(&mut cc, zigzag_i64(data_page_offset));
    // field 3: meta_data
    write_field_header(&mut cc, 3, &mut prev_cc, CT_STRUCT);
    cc.extend_from_slice(&md);
    cc.push(0); // STOP ColumnChunk
    cc
}

fn encode_row_group(col_chunks: &[Vec<u8>], total_byte_size: i64, num_rows: i64) -> Vec<u8> {
    let mut rg = Vec::new();
    let mut prev = 0i16;
    // field 1: columns list<ColumnChunk>
    write_field_header(&mut rg, 1, &mut prev, CT_LIST);
    write_list_header(&mut rg, col_chunks.len(), CT_STRUCT);
    for cc in col_chunks {
        rg.extend_from_slice(cc);
    }
    // field 2: total_byte_size
    write_field_header(&mut rg, 2, &mut prev, CT_I64);
    write_varint(&mut rg, zigzag_i64(total_byte_size));
    // field 3: num_rows
    write_field_header(&mut rg, 3, &mut prev, CT_I64);
    write_varint(&mut rg, zigzag_i64(num_rows));
    rg.push(0); // STOP RowGroup
    rg
}

fn encode_file_metadata(
    schema_elems: &[Vec<u8>],
    num_rows: i64,
    row_groups: &[Vec<u8>],
) -> Vec<u8> {
    let mut fm = Vec::new();
    let mut prev = 0i16;
    // field 1: version = 1
    write_field_header(&mut fm, 1, &mut prev, CT_I32);
    write_varint(&mut fm, zigzag_i32(1));
    // field 2: schema list<SchemaElement>
    write_field_header(&mut fm, 2, &mut prev, CT_LIST);
    write_list_header(&mut fm, schema_elems.len(), CT_STRUCT);
    for elem in schema_elems {
        fm.extend_from_slice(elem);
    }
    // field 3: num_rows
    write_field_header(&mut fm, 3, &mut prev, CT_I64);
    write_varint(&mut fm, zigzag_i64(num_rows));
    // field 4: row_groups list<RowGroup>
    write_field_header(&mut fm, 4, &mut prev, CT_LIST);
    write_list_header(&mut fm, row_groups.len(), CT_STRUCT);
    for rg in row_groups {
        fm.extend_from_slice(rg);
    }
    // field 6: created_by
    write_field_header(&mut fm, 6, &mut prev, CT_BINARY);
    write_string(&mut fm, "actua-timeline pure-rust parquet v1");
    fm.push(0); // STOP FileMetaData
    fm
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_valid_parquet_magic_and_footer_length() {
        let cols = vec![
            ParquetColumn::ListFloat64 {
                name: "observation.state".into(),
                rows: vec![vec![0.1, 0.2, 0.3], vec![0.4, 0.5, 0.6]],
            },
            ParquetColumn::ListFloat64 {
                name: "action".into(),
                rows: vec![vec![0.01, 0.02], vec![0.03, 0.04]],
            },
            ParquetColumn::Float64 {
                name: "timestamp".into(),
                values: vec![0.0, 0.02],
            },
            ParquetColumn::Int64 {
                name: "frame_index".into(),
                values: vec![0, 1],
            },
            ParquetColumn::Bool {
                name: "is_human_intervention".into(),
                values: vec![false, true],
            },
            ParquetColumn::Utf8String {
                name: "control_state".into(),
                values: vec!["POLICY_AUTONOMOUS".into(), "HUMAN_TAKEOVER".into()],
            },
        ];
        let bytes = write_parquet_bytes(&cols).unwrap();
        assert_eq!(&bytes[0..4], b"PAR1");
        assert_eq!(&bytes[bytes.len() - 4..], b"PAR1");
        let flen = u32::from_le_bytes(bytes[bytes.len() - 8..bytes.len() - 4].try_into().unwrap());
        assert!(flen > 0 && (flen as usize) < bytes.len() - 12);
    }
}
