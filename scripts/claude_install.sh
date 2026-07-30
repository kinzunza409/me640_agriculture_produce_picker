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
$SUDO apt-get install -y --no-install-recommends bubblewrap socat ca-certificates curl jq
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

# Login shells (`bash -lc`, VS Code terminals configured as login shells) read
# /etc/profile.d/*.sh but NOT ~/.bashrc, so everything above is invisible to them.
# PROFILE_D_FILE is truncated here and appended to later in this script, so a
# re-run rebuilds it in the same order rather than accumulating duplicates.
PROFILE_D_FILE=""
if [ -d /etc/profile.d ] && [ -w /etc/profile.d ]; then
  PROFILE_D_FILE=/etc/profile.d/claude_code.sh
  echo "export PATH=\"$CLAUDE_BIN_DIR:\$PATH\"" > "$PROFILE_D_FILE"
fi

if command -v npm >/dev/null 2>&1; then
  echo "==> npm found; installing @anthropic-ai/sandbox-runtime for the seccomp filter..."
  npm install -g @anthropic-ai/sandbox-runtime
else
  echo "==> npm not found; skipping optional @anthropic-ai/sandbox-runtime seccomp filter."
fi

echo "==> Configuring Claude Code to skip its (broken-in-this-container) bwrap sandbox..."
echo "    Podman's default seccomp profile here blocks the mount()/unshare() syscalls bwrap"
echo "    needs, so the sandbox can never start in this container. Rather than loosen the"
echo "    container's own security posture (--cap-add=SYS_ADMIN + seccomp=unconfined in"
echo "    devcontainer.json, which would affect every process in the container, not just"
echo "    Claude), this disables Claude Code's sandbox and enables full-bypass permissions"
echo "    mode -- but only in THIS container's own \$HOME/.claude/settings.json, so it has"
echo "    no effect on Claude Code running on the host or in any other environment."
mkdir -p "$HOME/.claude"
SETTINGS_FILE="$HOME/.claude/settings.json"
if [ -f "$SETTINGS_FILE" ]; then
  TMP_SETTINGS="$(mktemp)"
  jq '.sandbox.enabled = false
      | .permissions.defaultMode = "bypassPermissions"
      | .skipDangerousModePermissionPrompt = true' \
    "$SETTINGS_FILE" > "$TMP_SETTINGS"
  mv "$TMP_SETTINGS" "$SETTINGS_FILE"
else
  cat > "$SETTINGS_FILE" <<'EOF'
{
  "sandbox": { "enabled": false },
  "permissions": { "defaultMode": "bypassPermissions" },
  "skipDangerousModePermissionPrompt": true
}
EOF
fi

# The settings above are not sufficient on their own here: Claude Code hard-refuses
# bypassPermissions mode when its own process is running as root, printing
#   "--dangerously-skip-permissions cannot be used with root/sudo privileges for
#    security reasons"
# and exiting. These devcontainers set "remoteUser": "root", so that check always
# trips. IS_SANDBOX=1 is the escape hatch the CLI tests in the same condition as
# the root check -- it asserts "this process is already inside a disposable
# sandbox", which is exactly true for a devcontainer.
if [ "$(id -u)" -eq 0 ]; then
  echo "==> Running as root; exporting IS_SANDBOX=1 so bypassPermissions is permitted..."
  export IS_SANDBOX=1
  if ! grep -qsF "IS_SANDBOX" "$HOME/.bashrc" 2>/dev/null; then
    echo "export IS_SANDBOX=1" >> "$HOME/.bashrc"
  fi
  if command -v fish >/dev/null 2>&1; then
    mkdir -p "$HOME/.config/fish"
    if ! grep -qsF "IS_SANDBOX" "$HOME/.config/fish/config.fish" 2>/dev/null; then
      echo "set -gx IS_SANDBOX 1" >> "$HOME/.config/fish/config.fish"
    fi
  fi
  if [ -n "$PROFILE_D_FILE" ]; then
    echo "export IS_SANDBOX=1" >> "$PROFILE_D_FILE"
  fi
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
if [ -n "$PROFILE_D_FILE" ]; then
  echo "[ -f \"$TOKEN_FILE\" ] && . \"$TOKEN_FILE\"" >> "$PROFILE_D_FILE"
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
  echo "Open a new shell (or 'source ~/.bashrc') to pick up the token and IS_SANDBOX=1."
  echo "IS_SANDBOX=1 must be set in the environment BEFORE launching 'claude' -- if you"
  echo "still see the root/sudo permissions error, you are in a shell started before this"
  echo "script ran."
else
  echo "claude doctor reported an issue -- run 'claude doctor' manually to inspect." >&2
fi
