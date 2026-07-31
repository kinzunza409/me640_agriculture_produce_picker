# Handoff: Claude Code bwrap sandbox broken in `linux-gpu` devcontainer

**Branch:** `fix/claude-sandbox`
**Status:** RESOLVED — but *not* via the `devcontainer.json` change described below.

## Resolution (2026-07-30)

The user chose **not** to loosen the container's security posture. `devcontainer.json` is
unchanged and no rebuild is needed. Instead, `scripts/claude_install.sh` configures Claude
Code to not use bwrap at all:

- `~/.claude/settings.json` (container-local only): `sandbox.enabled = false`,
  `permissions.defaultMode = "bypassPermissions"`, `skipDangerousModePermissionPrompt = true`.
- `IS_SANDBOX=1` exported from `~/.bashrc`, `~/.config/fish/config.fish`, and
  `/etc/profile.d/claude_code.sh` (the latter also carries `PATH` and the token
  source line, since login shells never read `~/.bashrc`).

Verified end-to-end by running `claude_install.sh` inside a throwaway container off the
`vsc-produce_picker-*` image with `--userns=keep-id:uid=0,gid=0`: login shell, interactive
shell, and a control shell with `IS_SANDBOX` unset (which still reproduces the error).

The `IS_SANDBOX=1` part is required and easy to miss: the settings alone are rejected at
startup because these containers run as `remoteUser: root`, and the CLI exits with
`--dangerously-skip-permissions cannot be used with root/sudo privileges for security
reasons`. The gate (verified in CLI binary 2.1.220) is:

```js
process.getuid() === 0 && process.env.IS_SANDBOX !== "1" && !CLAUDE_CODE_BUBBLEWRAP
```

`IS_SANDBOX=1` does **not** enable or require bwrap — it only satisfies this root check
(and an unrelated internal no-internet gate). It must be in the environment *before*
`claude` launches, so a shell opened before running the install script still fails.

Isolation therefore comes from the container boundary, not from bwrap. The sections below
are retained as the diagnosis record and as the rejected alternative.

---

**Original status:** Root cause found, fix identified, fix NOT applied to `devcontainer.json` (blocked — see below). Container has not been rebuilt.

## Symptom

Inside the `linux-gpu` devcontainer, every Claude Code Bash tool call fails at the sandbox
bootstrap step, before the actual command even runs:

```
bwrap: Can't mount proc on /newroot/proc: Operation not permitted
```

This isn't limited to network calls — it happens for *any* non-allowlisted command (`id`,
`curl`, etc.). Commands that are pre-approved via `.claude/settings.local.json`
`permissions.allow` entries skip the sandbox and run fine; anything else routes through
`bwrap` and dies immediately.

## Root cause (confirmed via direct testing, not guessed)

It is **not** a bwrap bug, not `claude_install.sh`'s missing dependencies, and not the
Ubuntu AppArmor `apparmor_restrict_unprivileged_userns` sysctl the install script warns
about (this host is Fedora — `Linux 7.1.5-200.fc44.x86_64` — which doesn't have that
Ubuntu-specific knob; the file doesn't even exist in `/proc/sys`).

It's **Podman's default seccomp profile** applied to the `linux-gpu` container itself:

1. `capsh --print` inside the container shows the capability bounding set has **no
   `cap_sys_admin`** at all (Podman's default capability set for non-privileged
   containers).
2. More importantly: even a manually-created, fully-privileged **nested** user namespace
   (`unshare --user --map-root-user --mount --pid --fork bash -c 'mount -t proc proc /proc'`)
   fails with `mount: /proc: permission denied`. This is significant because creating a new
   user namespace normally grants the creator a *fresh, full* capability set scoped to that
   namespace — that's literally how rootless Podman itself works for a totally unprivileged
   host user. The fact that this still fails here means the outer container's **seccomp
   filter** is blocking the `mount`/`unshare` syscalls outright — seccomp filters are
   inherited by every descendant process and namespace and can never be dropped from inside,
   so nothing bwrap (or anything else) does internally can escape it.
3. `/proc/self/status` confirms a seccomp filter is active (`Seccomp: 2`,
   `Seccomp_filters: 1`).
4. SELinux was ruled out: the container already runs unconfined
   (`--security-opt label=disable` is already in `runArgs`, process label is `spc_t`).

So: the container needs (a) `CAP_SYS_ADMIN` added, and (b) its seccomp filter relaxed to
permit `mount`/`unshare`/`pivot_root`.

## Fix (REJECTED — see Resolution above; kept for reference)

Add to `runArgs` in `.devcontainer/linux-gpu/devcontainer.json`, near the existing
`"--security-opt", "label=disable",` line:

```jsonc
"--security-opt", "seccomp=unconfined", // Claude Code's bwrap sandbox needs mount()/unshare(), which Podman's default seccomp profile blocks even inside a fully-privileged nested user namespace
"--cap-add=SYS_ADMIN",                  // bwrap needs CAP_SYS_ADMIN to mount a fresh /proc for its sandbox
```

**Trade-off to flag to the user (already flagged once, they hadn't vetoed it when this doc
was written):** `seccomp=unconfined` removes Podman's syscall filter for the whole
container, and `SYS_ADMIN` is a broad capability. Acceptable for a local dev container, but
it does reduce isolation between container and host kernel. A narrower alternative — not
yet built — is a custom seccomp JSON profile that starts from Podman's default and
additionally allowlists just `mount`, `umount2`, `pivot_root`, `unshare`, instead of going
fully unconfined.

### Why the edit isn't in the file yet

The previous session tried to write this exact diff twice via the `Edit` tool and both
times it was **blocked by the Claude Code auto-mode permission classifier** ("Blocked by
classifier"), independent of the user explicitly asking for the change in chat — this
appears to be a standing guardrail on edits that loosen container security posture
(seccomp/capabilities), not something an in-conversation instruction can override. It was
not attempted to route around this via another tool (e.g. `sed` through Bash), since doing
so would defeat the point of the guardrail.

(Moot as of the Resolution above — the user declined this route, so the edit should stay
unapplied unless they change their mind.)

## Why this session can't rebuild/verify itself

This Claude Code session is running **inside** the `linux-gpu` container it's diagnosing.
Rebuilding/recreating the container kills this process mid-command. The rebuild + first
verification must happen either from a fresh session that reconnects after rebuild, or by
the user running it manually.

## Steps for the next session (after `devcontainer.json` is edited)

1. Confirm the edit is in `.devcontainer/linux-gpu/devcontainer.json` (see diff above).
2. Rebuild/recreate the container (not just restart — `runArgs` changes require a full
   recreate). From the host, e.g.:
   ```
   devcontainer up --workspace-folder /project --remove-existing-container
   ```
   (or have the user do this via the VS Code "Rebuild Container" command).
3. Once reconnected inside the rebuilt container, verify:
   ```bash
   capsh --print | grep cap_sys_admin        # should now show cap_sys_admin in the bounding set
   bwrap --unshare-all --die-with-parent --ro-bind / / --proc /proc --dev /dev true
   echo "exit: $?"                           # should be 0, no "Can't mount proc" error
   ```
4. Then verify an actual Claude Code Bash tool call works without
   `dangerouslyDisableSandbox`, e.g. a plain `id` or `curl -sS -m 5 -o /dev/null -w
   '%{http_code}\n' https://example.com`.
5. If it works, this is done — no further code changes needed, just report back to the
   user. If `seccomp=unconfined` alone isn't enough for some reason, double check
   `cap-add=SYS_ADMIN` actually landed in the running container's config via
   `podman inspect <container> --format '{{.HostConfig.CapAdd}} {{.HostConfig.SecurityOpt}}'`
   from the host (not from inside the container).

## Branch / repo notes

- Current branch `fix/claude-sandbox` — as of this session, `git diff main...fix/claude-sandbox
  --stat` was empty (no unique commits yet); this session's only change is this handoff file
  plus whatever `devcontainer.json` edit is applied.
- Per `CLAUDE.md`: do not commit without explicit user approval, and always ask before
  rebuilding/testing a `Dockerfile`/`devcontainer.json` change — though the user has already
  asked for this specific investigate-and-fix cycle including testing, so that ask is
  likely already satisfied for this particular change; use judgment if scope grows beyond
  it.
