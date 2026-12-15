# Setup (Ubuntu 22.04 / 24.04)

## 1. Base tools
```bash
sudo apt update
sudo apt install -y build-essential cmake git can-utils libgtest-dev python3-pip python3-venv
```

## 2. Virtual CAN
```bash
scripts/setup_vcan.sh
candump vcan0          # terminal 1
cansend vcan0 123#DEADBEEF   # terminal 2 -> terminal 1 shows the frame
```
vcan interfaces disappear after a reboot: run the script again. The script also loads `can-isotp` (needed for UDS).

## 3. Python
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## 4. NVIDIA driver (only needed for CARLA)
```bash
nvidia-smi                      # works? skip this step
sudo ubuntu-drivers install
sudo reboot                     # if a blue "MOK management" screen appears: Enroll MOK, enter your password
```

## 5. CARLA (later, not needed for Phase 1)
Test CARLA 1.0 first; fall back to 0.9.16 if it is too slow on a 6 GB GPU.
- Run at low quality: `./CarlaUnreal.sh -quality-level=Low` (1.0) or `./CarlaUE4.sh -quality-level=Low` (0.9.x)
- Install the matching Python API into the venv.
- Watch `nvidia-smi` while it runs. Rule: about 15 FPS or more, and under 5 GB VRAM, or switch versions.
- Then: `python3 -m sim.run_loop --carla --direct --scenario nominal`, later the full loop and `--scenario fog`
