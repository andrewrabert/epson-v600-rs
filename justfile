set default-list := true

# Build the single `epson-v600-rs` binary (CLI, server with embedded web UI, and desktop UI)
build:
    cargo build

# Run the server, e.g. `just server --config config.example.toml`
[positional-arguments]
server *args:
    cargo run -p v600-cli -- server "$@"

# Run the UI in a desktop window, e.g. `just ui --appliance http://epson-v600`
[positional-arguments]
ui *args:
    cargo run -p v600-cli -- ui "$@"

# Install the web build tool
web-setup:
    cargo install --locked trunk
    rustup target add wasm32-unknown-unknown

# Build the standalone web UI into dist/ (normally built and embedded automatically by `cargo build`)
web-build:
    cd crates/ui && trunk build --release --dist {{justfile_directory()}}/dist

# Run tests, optionally filtered by name
[positional-arguments]
test *args:
    cargo test --workspace "$@"

# Format the sources
fmt:
    cargo fmt --all

# Lint with clippy (warnings are errors), for the desktop and the web
clippy:
    cargo clippy --workspace --all-targets -- -D warnings
    cargo clippy -p epson-v600-ui --target wasm32-unknown-unknown -- -D warnings

# List direct dependencies with newer versions
outdated:
    cargo outdated --workspace --root-deps-only

# Find unused dependencies
machete:
    cargo machete
