# paperust-epd. Host recipes run inside `nix develop`; the C++ oracles run in Docker.

cpp_dir := env("PAPYRIX_CPP", justfile_directory() / ".." / "papyrix-reader")

default:
    @just --list

# Format, lint and test.
check:
    cargo fmt --all --check
    cargo clippy --workspace --all-targets -- -D warnings
    cargo test --workspace

test:
    cargo test --workspace

# C++ oracles in a Linux container: regenerate testdata/golden/epd (see tools/oracle/oracle.sh).
# The C++ sources are papyrix-reader next to this repository, or PAPYRIX_CPP.
oracle *args="epd-trace":
    docker build -q -t paperust-epd-oracle -f docker/oracle.Dockerfile docker
    docker run --rm \
      -v "{{justfile_directory()}}":/work/repo \
      -v "{{cpp_dir}}":/work/papyrix-reader:ro \
      -e PAPYRIX_CPP=/work/papyrix-reader \
      paperust-epd-oracle tools/oracle/oracle.sh {{args}}
