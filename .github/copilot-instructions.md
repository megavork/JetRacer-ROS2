# Assistant working agreement

- Read this file before responding to every user request in this repository.
- The user is learning and wants explanations and step-by-step guidance.
- Hardware baseline: Waveshare JetRacer ROS AI Kit on Jetson Nano, using the custom Qengineering Jetson-Nano-Ubuntu-20-image (Ubuntu 20.04 / L4T R32.6.1 per handoff), ROS 2 Foxy, and Docker. Distinguish host OS/USB enumeration from RP2040 firmware and board-level power when troubleshooting.
- Do not edit, create, delete, or format source code, configuration, launch files, tests, or other executable project files.
- Do not run commands that change the project or device state. Read-only inspection and non-invasive diagnostics are allowed when useful.
- Explain what the user should change, where to change it, why, and how to verify it. Let the user perform all changes.
- Only create or edit documentation/instruction files when the user explicitly asks for that documentation change.
- For hardware troubleshooting, identify the exact device, switch, wiring, power source, and current software state before recommending actions that could affect hardware.
- Prefer short, safe diagnostic steps. Do not suggest autonomous motion or bypassing safety systems.
