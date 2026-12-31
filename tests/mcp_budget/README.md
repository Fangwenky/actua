# Actua MCP Schema Token Budget Gate (`tests/mcp_budget/`)

Enforces the **Phase 1 (M1) MCP Schema token budget** frozen in [`docs/alignment.md`](../../docs/alignment.md) Section 2 and [`docs/prd/actua-v1-prd-and-protocols.md`](../../docs/prd/actua-v1-prd-and-protocols.md) Sections 1.3 & 3.1–3.2:

- Exactly **5 MCP primitives**: `define`, `simulate`, `observe`, `intervene`, `export`.
- Total compact wire JSON of `tools/list` strictly **`< 1,000` `o200k_base` tokens** (exit code non-zero when `total_tokens >= 1000`).

## Files

- `tools_list_baseline.json`: Faithful PRD Section 3.2 `tools/list` schema for the 5 primitives, runnable immediately before `actua-mcp` lands.
- `check_mcp_budget.py`: Standalone Python 3 gate script using `tiktoken.get_encoding("o200k_base")`.

## Usage

### Gate the baseline schema (exact `o200k_base`)

```bash
python3 tests/mcp_budget/check_mcp_budget.py --strict-tokenizer
# Or without modifying global Python via uv:
uv run --with tiktoken python3 tests/mcp_budget/check_mcp_budget.py --strict-tokenizer
```

### Gate a live `actua mcp` stdio server (once `actua-cli` / `actua-mcp` is built)

```bash
python3 tests/mcp_budget/check_mcp_budget.py \
  --cmd "./target/release/actua mcp --root ." \
  --strict-tokenizer \
  --json-out /tmp/mcp_budget.json \
  --markdown-out /tmp/mcp_budget.md
```

### Gate a dumped JSON file or stdin

```bash
cat exported_tools_list.json | python3 tests/mcp_budget/check_mcp_budget.py --input - --strict-tokenizer
```
