// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Recursive-descent parser for Actua DSL v0.1.

use crate::ast::{
    AssemblyDecl, AssertDecl, BinOp, CallArg, EntityDecl, Expr, GoalDecl, JointDecl, ModifierDecl,
    ParamDecl, Program, RobotBlockDecl, Statement, WorldDecl,
};
use crate::lexer::{tokenize, LexError, Token, TokenKind};
use actua_kernel::SourceSpan;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ParseError {
    #[error(transparent)]
    Lex(#[from] LexError),
    #[error("parse error at {line}:{col}: {message}")]
    Syntax {
        line: usize,
        col: usize,
        message: String,
    },
}

/// Maximum expression / container nesting depth permitted by the recursive-descent parser.
pub const MAX_PARSE_DEPTH: usize = 128;

pub fn parse_dsl(src: &str) -> Result<Program, ParseError> {
    let tokens = tokenize(src)?;
    let mut parser = Parser {
        tokens,
        pos: 0,
        depth: 0,
    };
    parser.parse_program()
}

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
    depth: usize,
}

impl Parser {
    fn with_depth<T>(
        &mut self,
        f: impl FnOnce(&mut Self) -> Result<T, ParseError>,
    ) -> Result<T, ParseError> {
        if self.depth >= MAX_PARSE_DEPTH {
            return self.err(format!(
                "expression nesting depth exceeded maximum limit ({MAX_PARSE_DEPTH})"
            ));
        }
        self.depth += 1;
        let res = f(self);
        self.depth -= 1;
        res
    }
    fn peek(&self) -> &Token {
        self.tokens
            .get(self.pos)
            .unwrap_or_else(|| self.tokens.last().unwrap())
    }

    fn peek_at(&self, offset: usize) -> &Token {
        self.tokens
            .get(self.pos + offset)
            .unwrap_or_else(|| self.tokens.last().unwrap())
    }

    fn peek_non_newline(&self) -> (&Token, usize) {
        let mut p = self.pos;
        while p < self.tokens.len() && self.tokens[p].kind == TokenKind::Newline {
            p += 1;
        }
        let tok = self
            .tokens
            .get(p)
            .unwrap_or_else(|| self.tokens.last().unwrap());
        (tok, p)
    }

    fn bump(&mut self) -> Token {
        let tok = self.peek().clone();
        if self.pos < self.tokens.len() - 1 {
            self.pos += 1;
        }
        tok
    }

    fn skip_newlines(&mut self) {
        while self.peek().kind == TokenKind::Newline {
            self.bump();
        }
    }

    fn err<T>(&self, msg: impl Into<String>) -> Result<T, ParseError> {
        let span = self.peek().span;
        Err(ParseError::Syntax {
            line: span.line,
            col: span.col,
            message: msg.into(),
        })
    }

    fn expect(&mut self, expected: TokenKind, label: &str) -> Result<Token, ParseError> {
        if self.peek().kind == expected {
            Ok(self.bump())
        } else {
            self.err(format!("expected {label}, found {:?}", self.peek().kind))
        }
    }

    fn expect_ident(&mut self, label: &str) -> Result<(String, SourceSpan), ParseError> {
        match self.peek().kind.clone() {
            TokenKind::Ident(name) => {
                let span = self.bump().span;
                Ok((name, span))
            }
            other => self.err(format!("expected {label}, found {other:?}")),
        }
    }

    fn parse_program(&mut self) -> Result<Program, ParseError> {
        let mut statements = Vec::new();
        loop {
            self.skip_newlines();
            if self.peek().kind == TokenKind::Eof {
                break;
            }
            statements.push(self.parse_statement()?);
            if self.peek().kind == TokenKind::Semicolon {
                self.bump();
            }
        }
        Ok(Program { statements })
    }

    fn parse_statement(&mut self) -> Result<Statement, ParseError> {
        match self.peek().kind.clone() {
            TokenKind::Ident(ref kw)
                if kw == "world" && self.peek_non_newline_after(1) == TokenKind::LBrace =>
            {
                Ok(Statement::World(self.parse_world()?))
            }
            TokenKind::Ident(ref kw) if kw == "robot" && self.is_named_block_start() => {
                Ok(Statement::RobotBlock(self.parse_robot_block()?))
            }
            TokenKind::Ident(ref kw) if kw == "assembly" && self.is_named_block_start() => {
                Ok(Statement::Assembly(self.parse_assembly_block()?))
            }
            TokenKind::Ident(ref kw) if kw == "param" => Ok(Statement::Param(self.parse_param()?)),
            TokenKind::Ident(ref kw) if kw == "joint" => Ok(Statement::Joint(self.parse_joint()?)),
            TokenKind::Ident(ref kw) if kw == "goal" => Ok(Statement::Goal(self.parse_goal()?)),
            TokenKind::Ident(ref kw) if kw == "assert" => {
                Ok(Statement::Assert(self.parse_assert()?))
            }
            TokenKind::Ident(_) => Ok(Statement::Entity(self.parse_entity()?)),
            other => self.err(format!("unexpected token at start of statement: {other:?}")),
        }
    }

    fn peek_non_newline_after(&self, offset: usize) -> TokenKind {
        let mut p = self.pos + offset;
        while p < self.tokens.len() && self.tokens[p].kind == TokenKind::Newline {
            p += 1;
        }
        self.tokens
            .get(p)
            .map(|t| t.kind.clone())
            .unwrap_or(TokenKind::Eof)
    }

    /// True if current token is followed by `<String|Ident> '{'` (e.g., `robot "panda" { ... }`
    /// or `assembly "fixture" { ... }`), distinguishing block syntax from pipe `robot = ...`.
    fn is_named_block_start(&self) -> bool {
        let mut p = self.pos + 1;
        while p < self.tokens.len() && self.tokens[p].kind == TokenKind::Newline {
            p += 1;
        }
        let Some(name_tok) = self.tokens.get(p) else {
            return false;
        };
        if !matches!(name_tok.kind, TokenKind::Str(_) | TokenKind::Ident(_)) {
            return false;
        }
        p += 1;
        while p < self.tokens.len() && self.tokens[p].kind == TokenKind::Newline {
            p += 1;
        }
        matches!(self.tokens.get(p).map(|t| &t.kind), Some(TokenKind::LBrace))
    }

    fn expect_block_name(&mut self, label: &str) -> Result<String, ParseError> {
        match self.peek().kind.clone() {
            TokenKind::Str(s) => {
                self.bump();
                Ok(s)
            }
            TokenKind::Ident(s) => {
                self.bump();
                Ok(s)
            }
            other => self.err(format!("expected {label}, found {other:?}")),
        }
    }

    fn parse_robot_block(&mut self) -> Result<RobotBlockDecl, ParseError> {
        let (_, span) = self.expect_ident("robot")?;
        self.skip_newlines();
        let name = self.expect_block_name("robot name")?;
        self.skip_newlines();
        self.expect(TokenKind::LBrace, "'{'")?;
        let mut fields = Vec::new();
        loop {
            self.skip_newlines();
            if self.peek().kind == TokenKind::RBrace {
                self.bump();
                break;
            }
            let (key, kspan) = self.expect_ident("robot field name")?;
            self.expect(TokenKind::Colon, "':'")?;
            let val = self.parse_expr()?;
            fields.push((key, val, kspan));
            if matches!(self.peek().kind, TokenKind::Comma | TokenKind::Semicolon) {
                self.bump();
            }
        }
        Ok(RobotBlockDecl { name, fields, span })
    }

    fn parse_assembly_block(&mut self) -> Result<AssemblyDecl, ParseError> {
        let (_, span) = self.expect_ident("assembly")?;
        self.skip_newlines();
        let name = self.expect_block_name("assembly name")?;
        self.skip_newlines();
        self.expect(TokenKind::LBrace, "'{'")?;
        let mut fields = Vec::new();
        let mut parts = Vec::new();
        loop {
            self.skip_newlines();
            if self.peek().kind == TokenKind::RBrace {
                self.bump();
                break;
            }
            if matches!(&self.peek().kind, TokenKind::Ident(s) if s == "part")
                && self.peek_non_newline_after(1) != TokenKind::Colon
            {
                self.bump(); // consume 'part'
                self.skip_newlines();
                parts.push(self.parse_entity()?);
            } else {
                let (key, kspan) = self.expect_ident("assembly field or 'part'")?;
                self.expect(TokenKind::Colon, "':'")?;
                let val = self.parse_expr()?;
                fields.push((key, val, kspan));
            }
            if matches!(self.peek().kind, TokenKind::Comma | TokenKind::Semicolon) {
                self.bump();
            }
        }
        Ok(AssemblyDecl {
            name,
            fields,
            parts,
            span,
        })
    }

    fn parse_world(&mut self) -> Result<WorldDecl, ParseError> {
        let (_, span) = self.expect_ident("world")?;
        self.skip_newlines();
        self.expect(TokenKind::LBrace, "'{'")?;
        let mut fields = Vec::new();
        loop {
            self.skip_newlines();
            if self.peek().kind == TokenKind::RBrace {
                self.bump();
                break;
            }
            let (key, kspan) = self.expect_ident("world field name")?;
            self.expect(TokenKind::Colon, "':'")?;
            let val = self.parse_expr()?;
            fields.push((key, val, kspan));
            if matches!(self.peek().kind, TokenKind::Comma | TokenKind::Semicolon) {
                self.bump();
            }
        }
        Ok(WorldDecl { fields, span })
    }

    fn parse_param(&mut self) -> Result<ParamDecl, ParseError> {
        let (_, span) = self.expect_ident("param")?;
        let (name, _) = self.expect_ident("parameter name")?;
        self.expect(TokenKind::Eq, "'='")?;
        let value = self.parse_expr()?;
        let range = if matches!(&self.peek().kind, TokenKind::Ident(s) if s == "range") {
            self.bump();
            self.expect(TokenKind::LParen, "'('")?;
            self.skip_newlines();
            let lo = self.parse_expr()?;
            self.expect(TokenKind::DotDot, "'..'")?;
            let hi = self.parse_expr()?;
            self.skip_newlines();
            self.expect(TokenKind::RParen, "')'")?;
            Some((lo, hi))
        } else {
            None
        };
        Ok(ParamDecl {
            name,
            value,
            range,
            span,
        })
    }

    fn parse_entity(&mut self) -> Result<EntityDecl, ParseError> {
        let (name, span) = self.expect_ident("entity name")?;
        self.expect(TokenKind::Eq, "'='")?;
        let (primitive, _) = self.expect_ident("primitive name")?;
        self.expect(TokenKind::LParen, "'('")?;
        let args = self.parse_arg_list()?;
        self.expect(TokenKind::RParen, "')'")?;

        let mut modifiers = Vec::new();
        loop {
            let (next_tok, next_pos) = self.peek_non_newline();
            if next_tok.kind == TokenKind::Pipe {
                self.pos = next_pos + 1;
                self.skip_newlines();
                let (mod_name, mspan) = self.expect_ident("modifier name")?;
                let mod_args = if self.peek().kind == TokenKind::LParen {
                    self.bump();
                    let a = self.parse_arg_list()?;
                    self.expect(TokenKind::RParen, "')'")?;
                    a
                } else {
                    Vec::new()
                };
                modifiers.push(ModifierDecl {
                    name: mod_name,
                    args: mod_args,
                    span: mspan,
                });
            } else {
                break;
            }
        }

        Ok(EntityDecl {
            name,
            primitive,
            args,
            modifiers,
            span,
        })
    }

    fn parse_joint(&mut self) -> Result<JointDecl, ParseError> {
        let (_, span) = self.expect_ident("joint")?;
        let (name, _) = self.expect_ident("joint name")?;
        self.expect(TokenKind::Colon, "':'")?;
        let (kind, _) = self.expect_ident("joint type")?;
        self.expect(TokenKind::LParen, "'('")?;
        let args = self.parse_arg_list()?;
        self.expect(TokenKind::RParen, "')'")?;
        Ok(JointDecl {
            name,
            kind,
            args,
            span,
        })
    }

    fn parse_goal(&mut self) -> Result<GoalDecl, ParseError> {
        let (_, span) = self.expect_ident("goal")?;
        let (name, _) = self.expect_ident("goal name")?;
        self.expect(TokenKind::Colon, "':'")?;
        let expr = self.parse_expr()?;
        let hold = if matches!(&self.peek().kind, TokenKind::Ident(s) if s == "hold") {
            self.bump();
            self.expect(TokenKind::LParen, "'('")?;
            let dur = self.parse_expr()?;
            self.expect(TokenKind::RParen, "')'")?;
            Some(dur)
        } else {
            None
        };
        Ok(GoalDecl {
            name,
            expr,
            hold,
            span,
        })
    }

    fn parse_assert(&mut self) -> Result<AssertDecl, ParseError> {
        let (_, span) = self.expect_ident("assert")?;
        let (name, _) = self.expect_ident("assert name")?;
        self.expect(TokenKind::Colon, "':'")?;
        let expr = self.parse_expr()?;
        Ok(AssertDecl { name, expr, span })
    }

    fn parse_arg_list(&mut self) -> Result<Vec<CallArg>, ParseError> {
        let mut args = Vec::new();
        loop {
            self.skip_newlines();
            if matches!(self.peek().kind, TokenKind::RParen | TokenKind::Eof) {
                break;
            }
            let arg_span = self.peek().span;
            let arg = if let TokenKind::Ident(key) = self.peek().kind.clone() {
                if self.peek_at(1).kind == TokenKind::Eq {
                    self.bump();
                    self.bump();
                    let val = self.parse_expr()?;
                    CallArg {
                        name: Some(key),
                        value: val,
                        span: arg_span,
                    }
                } else {
                    let val = self.parse_expr()?;
                    CallArg {
                        name: None,
                        value: val,
                        span: arg_span,
                    }
                }
            } else {
                let val = self.parse_expr()?;
                CallArg {
                    name: None,
                    value: val,
                    span: arg_span,
                }
            };
            args.push(arg);
            self.skip_newlines();
            if self.peek().kind == TokenKind::Comma {
                self.bump();
            } else {
                break;
            }
        }
        Ok(args)
    }

    fn parse_expr(&mut self) -> Result<Expr, ParseError> {
        self.with_depth(|p| p.parse_or())
    }

    fn parse_or(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_and()?;
        while matches!(&self.peek().kind, TokenKind::Ident(s) if s == "or") {
            self.bump();
            let right = self.parse_and()?;
            left = Expr::Binary {
                op: BinOp::Or,
                left: Box::new(left),
                right: Box::new(right),
            };
        }
        Ok(left)
    }

    fn parse_and(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_cmp()?;
        while matches!(&self.peek().kind, TokenKind::Ident(s) if s == "and") {
            self.bump();
            let right = self.parse_cmp()?;
            left = Expr::Binary {
                op: BinOp::And,
                left: Box::new(left),
                right: Box::new(right),
            };
        }
        Ok(left)
    }

    fn parse_cmp(&mut self) -> Result<Expr, ParseError> {
        let left = self.parse_add()?;
        let op = match self.peek().kind {
            TokenKind::Lt => Some(BinOp::Lt),
            TokenKind::LtEq => Some(BinOp::LtEq),
            TokenKind::Gt => Some(BinOp::Gt),
            TokenKind::GtEq => Some(BinOp::GtEq),
            TokenKind::EqEq => Some(BinOp::Eq),
            TokenKind::BangEq => Some(BinOp::Neq),
            _ => None,
        };
        if let Some(op) = op {
            self.bump();
            let right = self.parse_add()?;
            Ok(Expr::Binary {
                op,
                left: Box::new(left),
                right: Box::new(right),
            })
        } else {
            Ok(left)
        }
    }

    fn parse_add(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_mul()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Plus => BinOp::Add,
                TokenKind::Minus => BinOp::Sub,
                _ => break,
            };
            self.bump();
            let right = self.parse_mul()?;
            left = Expr::Binary {
                op,
                left: Box::new(left),
                right: Box::new(right),
            };
        }
        Ok(left)
    }

    fn parse_mul(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_unary()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Star => BinOp::Mul,
                TokenKind::Slash => BinOp::Div,
                _ => break,
            };
            self.bump();
            let right = self.parse_unary()?;
            left = Expr::Binary {
                op,
                left: Box::new(left),
                right: Box::new(right),
            };
        }
        Ok(left)
    }

    fn parse_unary(&mut self) -> Result<Expr, ParseError> {
        self.with_depth(|p| match p.peek().kind {
            TokenKind::Minus => {
                p.bump();
                let inner = p.parse_unary()?;
                match inner {
                    Expr::Number { value, unit } => Ok(Expr::Number {
                        value: -value,
                        unit,
                    }),
                    other => Ok(Expr::UnaryNeg(Box::new(other))),
                }
            }
            TokenKind::Plus => {
                p.bump();
                p.parse_unary()
            }
            _ => p.parse_primary(),
        })
    }

    fn parse_primary(&mut self) -> Result<Expr, ParseError> {
        match self.peek().kind.clone() {
            TokenKind::Number(value, mut unit) => {
                self.bump();
                // Consume space-separated compound units on the same line:
                // e.g. `-9.81 m/s^2`, `1240 kg/m^3`, `0.01 m/s`, `0.1 rad/s`, `12 N*m`
                if unit.is_none() {
                    unit = self.try_consume_compound_unit();
                }
                Ok(Expr::Number { value, unit })
            }
            TokenKind::Str(s) => {
                self.bump();
                Ok(Expr::Str(s))
            }
            TokenKind::LParen => {
                self.bump();
                self.skip_newlines();
                let first = self.parse_expr()?;
                self.skip_newlines();
                if self.peek().kind == TokenKind::Comma {
                    let mut items = vec![first];
                    while self.peek().kind == TokenKind::Comma {
                        self.bump();
                        self.skip_newlines();
                        if self.peek().kind == TokenKind::RParen {
                            break;
                        }
                        items.push(self.parse_expr()?);
                        self.skip_newlines();
                    }
                    self.expect(TokenKind::RParen, "')'")?;
                    Ok(Expr::Tuple(items))
                } else {
                    self.expect(TokenKind::RParen, "')'")?;
                    Ok(first)
                }
            }
            TokenKind::LBracket => {
                self.bump();
                let mut items = Vec::new();
                loop {
                    self.skip_newlines();
                    if self.peek().kind == TokenKind::RBracket {
                        self.bump();
                        break;
                    }
                    items.push(self.parse_expr()?);
                    self.skip_newlines();
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        self.expect(TokenKind::RBracket, "']'")?;
                        break;
                    }
                }
                Ok(Expr::List(items))
            }
            TokenKind::Ident(first) => {
                self.bump();
                if first == "true" && self.peek().kind != TokenKind::Dot {
                    return Ok(Expr::Bool(true));
                }
                if first == "false" && self.peek().kind != TokenKind::Dot {
                    return Ok(Expr::Bool(false));
                }
                let mut path = vec![first];
                while self.peek().kind == TokenKind::Dot {
                    self.bump();
                    let (seg, _) = self.expect_ident("identifier after '.'")?;
                    path.push(seg);
                }
                if self.peek().kind == TokenKind::LParen {
                    self.bump();
                    let args = self.parse_arg_list()?;
                    self.expect(TokenKind::RParen, "')'")?;
                    Ok(Expr::Call { callee: path, args })
                } else {
                    Ok(Expr::Path(path))
                }
            }
            other => self.err(format!("unexpected token in expression: {other:?}")),
        }
    }

    fn try_consume_compound_unit(&mut self) -> Option<String> {
        let TokenKind::Ident(ref head) = self.peek().kind else {
            return None;
        };
        let is_unit_head = matches!(
            head.as_str(),
            "m" | "cm" | "mm" | "in" | "kg" | "g" | "s" | "ms" | "deg" | "rad" | "Hz" | "N"
        );
        if !is_unit_head {
            return None;
        }
        // Avoid consuming identifiers that start a call or keyword like `hold(...)`
        if self.peek_at(1).kind == TokenKind::LParen {
            return None;
        }
        let mut unit = head.clone();
        self.bump();

        // Optional `/denom[^exp]` or `*other`
        if matches!(self.peek().kind, TokenKind::Slash | TokenKind::Star) {
            if let TokenKind::Ident(ref next_u) = self.peek_at(1).kind {
                let op_ch = if self.peek().kind == TokenKind::Slash {
                    '/'
                } else {
                    '*'
                };
                unit.push(op_ch);
                unit.push_str(next_u);
                self.bump();
                self.bump();
                if self.peek().kind == TokenKind::Caret {
                    if let TokenKind::Number(exp, None) = self.peek_at(1).kind {
                        unit.push('^');
                        unit.push_str(&(exp as i64).to_string());
                        self.bump();
                        self.bump();
                    }
                }
            }
        }
        Some(unit)
    }
}
