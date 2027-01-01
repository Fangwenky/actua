// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Abstract Syntax Tree for Actua DSL v0.2.

use actua_kernel::SourceSpan;

#[derive(Debug, Clone, PartialEq)]
pub struct Program {
    pub statements: Vec<Statement>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Statement {
    World(WorldDecl),
    Param(ParamDecl),
    Entity(EntityDecl),
    RobotBlock(RobotBlockDecl),
    Assembly(AssemblyDecl),
    Joint(JointDecl),
    Goal(GoalDecl),
    Assert(AssertDecl),
}

/// First-class declarative robot block: `robot "panda" { source: "...", keyframe: "home", mount_on: "table", ... }`.
#[derive(Debug, Clone, PartialEq)]
pub struct RobotBlockDecl {
    pub name: String,
    pub fields: Vec<(String, Expr, SourceSpan)>,
    pub span: SourceSpan,
}

/// Composite multi-part rigid body assembly block: `assembly "stand" { place: ..., part p = ... }`.
#[derive(Debug, Clone, PartialEq)]
pub struct AssemblyDecl {
    pub name: String,
    pub fields: Vec<(String, Expr, SourceSpan)>,
    pub parts: Vec<EntityDecl>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WorldDecl {
    pub fields: Vec<(String, Expr, SourceSpan)>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParamDecl {
    pub name: String,
    pub value: Expr,
    pub range: Option<(Expr, Expr)>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EntityDecl {
    pub name: String,
    pub primitive: String,
    pub args: Vec<CallArg>,
    pub modifiers: Vec<ModifierDecl>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ModifierDecl {
    pub name: String,
    pub args: Vec<CallArg>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointDecl {
    pub name: String,
    pub kind: String,
    pub args: Vec<CallArg>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GoalDecl {
    pub name: String,
    pub expr: Expr,
    pub hold: Option<Expr>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AssertDecl {
    pub name: String,
    pub expr: Expr,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CallArg {
    pub name: Option<String>,
    pub value: Expr,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Lt,
    LtEq,
    Gt,
    GtEq,
    Eq,
    Neq,
    And,
    Or,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Expr {
    Number {
        value: f64,
        unit: Option<String>,
    },
    Str(String),
    Bool(bool),
    Path(Vec<String>),
    Tuple(Vec<Expr>),
    List(Vec<Expr>),
    Call {
        callee: Vec<String>,
        args: Vec<CallArg>,
    },
    UnaryNeg(Box<Expr>),
    Binary {
        op: BinOp,
        left: Box<Expr>,
        right: Box<Expr>,
    },
}

impl Expr {
    /// Format an expression back into a canonical readable string (used for Goal expressions).
    pub fn to_canonical_string(&self) -> String {
        match self {
            Expr::Number { value, unit } => match unit {
                Some(u) => format!("{value}{u}"),
                None => format!("{value}"),
            },
            Expr::Str(s) => format!("\"{s}\""),
            Expr::Bool(b) => b.to_string(),
            Expr::Path(parts) => parts.join("."),
            Expr::Tuple(items) => {
                let inner: Vec<String> = items.iter().map(Expr::to_canonical_string).collect();
                format!("({})", inner.join(", "))
            }
            Expr::List(items) => {
                let inner: Vec<String> = items.iter().map(Expr::to_canonical_string).collect();
                format!("[{}]", inner.join(", "))
            }
            Expr::Call { callee, args } => {
                let inner: Vec<String> = args
                    .iter()
                    .map(|a| match &a.name {
                        Some(n) => format!("{n}={}", a.value.to_canonical_string()),
                        None => a.value.to_canonical_string(),
                    })
                    .collect();
                format!("{}({})", callee.join("."), inner.join(", "))
            }
            Expr::UnaryNeg(e) => format!("-{}", e.to_canonical_string()),
            Expr::Binary { op, left, right } => {
                let sym = match op {
                    BinOp::Add => "+",
                    BinOp::Sub => "-",
                    BinOp::Mul => "*",
                    BinOp::Div => "/",
                    BinOp::Lt => "<",
                    BinOp::LtEq => "<=",
                    BinOp::Gt => ">",
                    BinOp::GtEq => ">=",
                    BinOp::Eq => "==",
                    BinOp::Neq => "!=",
                    BinOp::And => "and",
                    BinOp::Or => "or",
                };
                format!(
                    "{} {sym} {}",
                    left.to_canonical_string(),
                    right.to_canonical_string()
                )
            }
        }
    }
}
