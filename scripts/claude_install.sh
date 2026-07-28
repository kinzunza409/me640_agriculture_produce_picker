#!/usr/bin/env bash
# Installs Claude Code CLI and its sandbox dependencies inside a running
# devcontainer, then prompts for an OAuth token to sign in non-interactively.
#
# Supports both the jazzy-minimal and linux-gpu (osrf/ros:jazzy-desktop-full)
# devcontainer images -- both are Ubuntu/Debian-based (apt), which is the
# only thing this script relies on.
#
# Run this manually inside a shell in the running container, e.g.:
#   bash /project/scripts/claude_install.sh
#
# It is NOT meant to run during `docker build`: it needs an interactive
# terminal to accept the OAuth token, and baking a long-lived credential
# into an image layer would be unsafe.

set -euo pipefail

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
  SUDO="sudo"
fi

echo "==> Installing sandbox dependencies (bubblewrap, socat)..."
$SUDO apt-get update
$SUDO apt-get install -y --no-install-recommends bubblewrap socat ca-certificates curl
$SUDO rm -rf /var/lib/apt/lists/*

if command -v sysctl >/dev/null 2>&1; then
  restrict="$(sysctl -n kernel.apparmor_restrict_unprivileged_userns 2>/dev/null || true)"
  if [ "$restrict" = "1" ]; then
    echo "WARNING: the host kernel has kernel.apparmor_restrict_unprivileged_userns=1." >&2
    echo "         bubblewrap may fail to create the user namespaces the sandbox needs." >&2
    echo "         This is a HOST-level setting and must be relaxed there (e.g. an" >&2
    echo "         AppArmor profile allowing unprivileged userns for bwrap), not in" >&2
    echo "         this container." >&2
  fi
fi

echo "==> Installing Claude Code CLI (native installer)..."
curl -fsSL https://claude.ai/install.sh | bash

CLAUDE_BIN_DIR="$HOME/.local/bin"
if ! grep -qsF "$CLAUDE_BIN_DIR" "$HOME/.bashrc" 2>/dev/null; then
  echo "export PATH=\"$CLAUDE_BIN_DIR:\$PATH\"" >> "$HOME/.bashrc"
fi
if command -v fish >/dev/null 2>&1; then
  mkdir -p "$HOME/.config/fish"
  if ! grep -qsF "$CLAUDE_BIN_DIR" "$HOME/.config/fish/config.fish" 2>/dev/null; then
    echo "fish_add_path $CLAUDE_BIN_DIR" >> "$HOME/.config/fish/config.fish"
  fi
fi
export PATH="$CLAUDE_BIN_DIR:$PATH"

if command -v npm >/dev/null 2>&1; then
  echo "==> npm found; installing @anthropic-ai/sandbox-runtime for the seccomp filter..."
  npm install -g @anthropic-ai/sandbox-runtime
else
  echo "==> npm not found; skipping optional @anthropic-ai/sandbox-runtime seccomp filter."
fi

echo
echo "==> Claude Code sign-in"
echo "    On a machine with a browser, run 'claude setup-token' to generate a"
echo "    long-lived OAuth token, then paste it below (input is hidden)."
read -r -s -p "Paste your Claude Code OAuth token: " CLAUDE_TOKEN
echo

if [ -z "$CLAUDE_TOKEN" ]; then
  echo "No token entered; skipping sign-in. Re-run this script, or set" >&2
  echo "CLAUDE_CODE_OAUTH_TOKEN manually, when you have a token." >&2
  exit 0
fi

mkdir -p "$HOME/.claude"
TOKEN_FILE="$HOME/.claude/oauth_token.env"
printf 'export CLAUDE_CODE_OAUTH_TOKEN=%q\n' "$CLAUDE_TOKEN" > "$TOKEN_FILE"
chmod 600 "$TOKEN_FILE"

if ! grep -qsF "$TOKEN_FILE" "$HOME/.bashrc" 2>/dev/null; then
  echo "[ -f \"$TOKEN_FILE\" ] && source \"$TOKEN_FILE\"" >> "$HOME/.bashrc"
fi
if command -v fish >/dev/null 2>&1; then
  if ! grep -qsF "$TOKEN_FILE" "$HOME/.config/fish/config.fish" 2>/dev/null; then
    {
      echo "if test -f $TOKEN_FILE"
      echo "    set -gx CLAUDE_CODE_OAUTH_TOKEN (grep -o '=.*' $TOKEN_FILE | cut -c2-)"
      echo "end"
    } >> "$HOME/.config/fish/config.fish"
  fi
fi

export CLAUDE_CODE_OAUTH_TOKEN="$CLAUDE_TOKEN"

echo "==> Verifying sign-in..."
if claude doctor >/dev/null 2>&1; then
  echo "Claude Code installed. Token stored in $TOKEN_FILE (mode 600) and sourced"
  echo "from ~/.bashrc$(command -v fish >/dev/null 2>&1 && echo " / ~/.config/fish/config.fish")."
  echo "Open a new shell (or 'source ~/.bashrc') to pick it up."
else
  echo "claude doctor reported an issue -- run 'claude doctor' manually to inspect." >&2
fi
