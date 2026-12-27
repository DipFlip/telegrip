# telegrip - SO100 Robot Arm Teleoperation System

An open source teleoperation control system for the [SO100 robot arm](https://github.com/TheRobotStudio/SO-ARM100) that supports input from VR controllers or keyboards with shared inverse kinematics, 3D visualization and a web UI.

<img src="web-ui/media/telegrip_instructions.jpg" alt="VR Controller Instructions" width="400">

*Using a VR headset like the Meta Quest and the built-in WebXR app, controller movements are streamed to the telegrip controller so you can record training data without a dedicated leader arm.*

https://github.com/user-attachments/assets/e21168b5-e9b4-4c83-ab4d-a15cb470d11b

*telegrip operation of two SO-100 arms using a Quest 3 headset*

## Installation

You need one or two SO100 arms connected over USB, Python 3.12+ (required by LeRobot) and, optionally, a VR headset with WebXR support such as a Meta Quest.

Install [LeRobot](https://github.com/huggingface/lerobot) and telegrip:

```bash
git clone https://github.com/huggingface/lerobot.git
git clone https://github.com/DipFlip/telegrip.git
cd telegrip
pip install -e "../lerobot[feetech]"
pip install -e .
```

Or with [uv](https://docs.astral.sh/uv/), replace the two `pip` lines with:

```bash
uv venv --python 3.12
source .venv/bin/activate
uv pip install -e "../lerobot[feetech]"
uv pip install -e .
```

If PyBullet fails to build on macOS, put `CFLAGS="-Dfdopen=fdopen"` in front of the last command.

## Usage

```bash
telegrip
```

Open the address it prints in a browser, and in your VR headset's browser to use the VR app. Self-signed SSL certificates are created on the first start, which requires `openssl`.

The first time, set the robot arm ports in the settings menu (top right) or in `config.yaml`. You may also be asked to calibrate the arms as shown in [this guide](https://github.com/huggingface/lerobot/blob/8cfab3882480bdde38e42d93a9752de5ed42cae2/examples/10_use_so100.md#e-calibrate).

When the arms are found (green indicators), click "Connect Robot" to control them with the keyboard or VR headset. The controls are shown in the web UI.

### Command Line Options

```bash
telegrip [OPTIONS]

Options:
  --no-robot        Disable robot connection (visualization only)
  --no-sim          Disable PyBullet simulation and inverse kinematics
  --no-viz          Disable PyBullet visualization (headless mode)
  --no-vr           Disable VR WebSocket server
  --no-keyboard     Disable keyboard input
  --autoconnect     Automatically connect to robot motors on startup
  --log-level LEVEL Set logging level: debug, info, warning, error, critical (default: warning)
  --https-port PORT HTTPS server port (default: 8443)
  --ws-port PORT    WebSocket server port (default: 8442)
  --host HOST       Host IP address (default: 0.0.0.0)
  --urdf PATH       Path to robot URDF file
  --left-port PORT  Left arm serial port (default: from config.yaml)
  --right-port PORT Right arm serial port (default: from config.yaml)
```

## License

MIT, see [LICENSE](LICENSE).
