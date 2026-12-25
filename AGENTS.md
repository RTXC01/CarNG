# STRATOS • session protocol
Build an original 2026 two-seat Stratos Prerunner for BeamNG.drive, targeting modern official fidelity. Preserve the orange shoulders, lit angular nose, black intake roof, exposed long travel and paired vertical spares. Driving is only one milestone.

Read PROGRESS.md and ROADMAP.md next. Inspect git status, latest checkpoint, relevant scripts, measurements and known issues. Resume existing work. Recheck paths, software versions, memory and free disk before heavy jobs. Save source, tests, current issues, log and progress before leaving.

Windows project C:/Users/audiu/Documents/CarNG. Read-only game C:/Program Files (x86)/Steam/steamapps/common/BeamNG.drive. User root C:/Users/audiu/AppData/Local/BeamNG/BeamNG.drive/current. Only deploy to mods/unpacked/stratos under that user root. No game edits, proprietary asset copies, unrelated cleanup or purchases. Pushing, uploading and publishing (including remote repos, releases, packages and mod distribution) are allowed. Keep editable master and production meshes separate. Preserve hand edits when regenerating.

Follow a standard software development workflow: keep `main` clean and releasable, do work on dedicated feature/fix branches, make small focused commits, push branches and open pull requests with clear summaries, test/evidence verification and review before merging into `main`, and cut versioned tags/releases with changelog updates when publishing.

Use registered blender MCP for scene inspection and Python, and beamng native MCP at http://127.0.0.1:29292/mcp. Discover current schemas first. Check get_status before disruptive actions. Gridmap V2 may need over a minute. Check logs before retries. Vehicle Lua and screenshot_image are asynchronous. Inspect real deformation and parts, log configuration, build, setup, initial state, telemetry, before/after images, errors, damage and instability. Compare like-for-like against official benchmarks. Never infer simulation success from static checks.

SI units. engineering/vehicle_spec.json owns dimensions. engineering/hardpoints.json supplies layout relative to those dimensions. Validate generated geometry in Blender with six renders, alternate light, overlays and measured clearances, then in game once exportable. Reopen earlier phases when tests expose issues. Keep every unverified target labelled.
The owner explicitly selected a rear-mid V8 and gearbox behind the seats. Preserve this arrangement. The front-engine study tag is historical only.
