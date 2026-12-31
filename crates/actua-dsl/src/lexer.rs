// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Lexer for Actua DSL v0.1 with exact line/column source spans.

use actua_kernel::SourceSpan;
use thiserror::Error;

#[derive(Debug, Clone, PartialEq)]
pub enum TokenKind {
    Ident(String),
    Number(f64, Option<String>),
    Str(String),
    LBrace,
    RBrace,
    LParen,
    RParen,
    LBracket,
    RBracket,
    Pipe,
    Colon,
    Comma,
    Semicolon,
    Eq,
    EqEq,
    BangEq,
    Lt,
    LtEq,
    Gt,
    GtEq,
    Dot,
    DotDot,
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    Newline,
    Eof,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Token {
    pub kind: TokenKind,
    pub span: SourceSpan,
}

#[derive(Debug, Error)]
#[error("lex error at {line}:{col}: {message}")]
pub struct LexError {
    pub line: usize,
    pub col: usize,
    pub message: String,
}

pub fn tokenize(src: &str) -> Result<Vec<Token>, LexError> {
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    let mut line = 1usize;
    let mut col = 1usize;
    let mut tokens = Vec::new();

    while i < len {
        let ch = bytes[i] as char;
        match ch {
            ' ' | '\t' | '\r' => {
                i += 1;
                col += 1;
            }
            '\n' => {
                tokens.push(Token {
                    kind: TokenKind::Newline,
                    span: SourceSpan { line, col },
                });
                i += 1;
                line += 1;
                col = 1;
            }
            '#' => {
                while i < len && bytes[i] != b'\n' {
                    i += 1;
                    col += 1;
                }
            }
            '"' => {
                let start_span = SourceSpan { line, col };
                i += 1;
                col += 1;
                let mut s = String::new();
                let mut closed = false;
                while i < len {
                    let c = bytes[i] as char;
                    if c == '"' {
                        i += 1;
                        col += 1;
                        closed = true;
                        break;
                    } else if c == '\\' && i + 1 < len {
                        i += 1;
                        col += 1;
                        let esc = src[i..].chars().next().unwrap();
                        match esc {
                            'n' => s.push('\n'),
                            't' => s.push('\t'),
                            'r' => s.push('\r'),
                            '"' => s.push('"'),
                            '\\' => s.push('\\'),
                            other => s.push(other),
                        }
                        i += esc.len_utf8();
                        col += 1;
                    } else if c == '\n' {
                        return Err(LexError {
                            line: start_span.line,
                            col: start_span.col,
                            message: "unterminated string literal".to_string(),
                        });
                    } else {
                        let rest = &src[i..];
                        let next_char = rest.chars().next().unwrap();
                        s.push(next_char);
                        i += next_char.len_utf8();
                        col += 1;
                    }
                }
                if !closed {
                    return Err(LexError {
                        line: start_span.line,
                        col: start_span.col,
                        message: "unterminated string literal".to_string(),
                    });
                }
                tokens.push(Token {
                    kind: TokenKind::Str(s),
                    span: start_span,
                });
            }
            '{' => {
                tokens.push(Token {
                    kind: TokenKind::LBrace,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '}' => {
                tokens.push(Token {
                    kind: TokenKind::RBrace,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '(' => {
                tokens.push(Token {
                    kind: TokenKind::LParen,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            ')' => {
                tokens.push(Token {
                    kind: TokenKind::RParen,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '[' => {
                tokens.push(Token {
                    kind: TokenKind::LBracket,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            ']' => {
                tokens.push(Token {
                    kind: TokenKind::RBracket,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '|' => {
                tokens.push(Token {
                    kind: TokenKind::Pipe,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            ':' => {
                tokens.push(Token {
                    kind: TokenKind::Colon,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            ',' => {
                tokens.push(Token {
                    kind: TokenKind::Comma,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            ';' => {
                tokens.push(Token {
                    kind: TokenKind::Semicolon,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '+' => {
                tokens.push(Token {
                    kind: TokenKind::Plus,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '-' => {
                tokens.push(Token {
                    kind: TokenKind::Minus,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '*' => {
                tokens.push(Token {
                    kind: TokenKind::Star,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '/' => {
                tokens.push(Token {
                    kind: TokenKind::Slash,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '^' => {
                tokens.push(Token {
                    kind: TokenKind::Caret,
                    span: SourceSpan { line, col },
                });
                i += 1;
                col += 1;
            }
            '.' => {
                let span = SourceSpan { line, col };
                if i + 1 < len && bytes[i + 1] == b'.' {
                    tokens.push(Token {
                        kind: TokenKind::DotDot,
                        span,
                    });
                    i += 2;
                    col += 2;
                } else {
                    tokens.push(Token {
                        kind: TokenKind::Dot,
                        span,
                    });
                    i += 1;
                    col += 1;
                }
            }
            '=' => {
                let span = SourceSpan { line, col };
                if i + 1 < len && bytes[i + 1] == b'=' {
                    tokens.push(Token {
                        kind: TokenKind::EqEq,
                        span,
                    });
                    i += 2;
                    col += 2;
                } else {
                    tokens.push(Token {
                        kind: TokenKind::Eq,
                        span,
                    });
                    i += 1;
                    col += 1;
                }
            }
            '!' => {
                let span = SourceSpan { line, col };
                if i + 1 < len && bytes[i + 1] == b'=' {
                    tokens.push(Token {
                        kind: TokenKind::BangEq,
                        span,
                    });
                    i += 2;
                    col += 2;
                } else {
                    return Err(LexError {
                        line,
                        col,
                        message: "unexpected '!' (expected '!=')".to_string(),
                    });
                }
            }
            '<' => {
                let span = SourceSpan { line, col };
                if i + 1 < len && bytes[i + 1] == b'=' {
                    tokens.push(Token {
                        kind: TokenKind::LtEq,
                        span,
                    });
                    i += 2;
                    col += 2;
                } else {
                    tokens.push(Token {
                        kind: TokenKind::Lt,
                        span,
                    });
                    i += 1;
                    col += 1;
                }
            }
            '>' => {
                let span = SourceSpan { line, col };
                if i + 1 < len && bytes[i + 1] == b'=' {
                    tokens.push(Token {
                        kind: TokenKind::GtEq,
                        span,
                    });
                    i += 2;
                    col += 2;
                } else {
                    tokens.push(Token {
                        kind: TokenKind::Gt,
                        span,
                    });
                    i += 1;
                    col += 1;
                }
            }
            c if c.is_ascii_digit() => {
                let span = SourceSpan { line, col };
                let start = i;
                while i < len && bytes[i].is_ascii_digit() {
                    i += 1;
                    col += 1;
                }
                if i < len && bytes[i] == b'.' && (i + 1 >= len || bytes[i + 1] != b'.') {
                    i += 1;
                    col += 1;
                    while i < len && bytes[i].is_ascii_digit() {
                        i += 1;
                        col += 1;
                    }
                }
                if i < len && (bytes[i] == b'e' || bytes[i] == b'E') {
                    let save_i = i;
                    let save_col = col;
                    i += 1;
                    col += 1;
                    if i < len && (bytes[i] == b'+' || bytes[i] == b'-') {
                        i += 1;
                        col += 1;
                    }
                    if i < len && bytes[i].is_ascii_digit() {
                        while i < len && bytes[i].is_ascii_digit() {
                            i += 1;
                            col += 1;
                        }
                    } else {
                        i = save_i;
                        col = save_col;
                    }
                }
                let num_str = &src[start..i];
                let val: f64 = num_str.parse().map_err(|_| LexError {
                    line: span.line,
                    col: span.col,
                    message: format!("invalid number literal '{num_str}'"),
                })?;

                // Optional immediately-attached unit suffix (e.g. 25deg, 2ms, 0.5kg, 20cm, 50Hz)
                let unit = if i < len && bytes[i].is_ascii_alphabetic() {
                    let ustart = i;
                    while i < len && bytes[i].is_ascii_alphabetic() {
                        i += 1;
                        col += 1;
                    }
                    Some(src[ustart..i].to_string())
                } else {
                    None
                };

                tokens.push(Token {
                    kind: TokenKind::Number(val, unit),
                    span,
                });
            }
            c if c.is_ascii_alphabetic() || c == '_' => {
                let span = SourceSpan { line, col };
                let start = i;
                while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                    i += 1;
                    col += 1;
                }
                tokens.push(Token {
                    kind: TokenKind::Ident(src[start..i].to_string()),
                    span,
                });
            }
            _ => {
                let unexpected = src[i..].chars().next().unwrap_or(ch);
                return Err(LexError {
                    line,
                    col,
                    message: format!("unexpected character '{unexpected}'"),
                });
            }
        }
    }

    tokens.push(Token {
        kind: TokenKind::Eof,
        span: SourceSpan { line, col },
    });
    Ok(tokens)
}
