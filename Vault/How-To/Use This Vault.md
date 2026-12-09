---
tags: [how-to, obsidian]
---
# Use This Vault

This folder (`Quickstart/Vault`) is an **Obsidian vault**: plain Markdown notes linked to each other. It lives in the code repo, so it goes to GitHub with the code and both computers have it.

## Open it in Obsidian (first time)
1. Start **Obsidian**.
2. In the vault chooser, next to **"Open folder as vault"**, click **Open**.
   (If a vault is already open: bottom-left vault name → **Manage vaults…** → **Open folder as vault**.)
3. Pick `C:\Users\<you>\StudioProjects\Quickstart\Vault` → **Select folder**.
4. Open **[[Home]]** from the file list on the left.

## Useful keys
| Key | What it does |
|---|---|
| **Ctrl+O** | Jump to any note by typing its name |
| **Ctrl+Shift+F** | Search all notes |
| **Ctrl+G** | Graph view: see how notes link |
| **Ctrl+E** | Switch between editing and reading view |
| Type `[[` | Link to another note |

Search `tag:#untested` to find everything not tried on the robot yet.

## Keeping it up to date
- When a feature, port, button or constant changes, update the matching note (and its `updated:` date).
- Claude Code updates the vault too when it changes the code (it's in `CLAUDE.md`).
- `FEATURE_LIST.md`, `CLAUDE.md` and `FTC_HANDOFF.md` in the repo root stay the short lists for Claude. The vault is the readable, linked version for the team.
- Commit vault changes on your branch together with the code they describe ([[Branches and GitHub]]).
- Obsidian's own window layout (`.obsidian/workspace*.json`) isn't saved to git, so the two computers don't fight over it.
