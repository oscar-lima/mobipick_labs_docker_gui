# Installation on a fresh Ubuntu PC

This guide takes a fresh Ubuntu 22.04, 24.04 or 26.04 desktop to a running Mobipick simulation. Everything ROS related runs in Docker, so you do **not** need to install ROS.

**You need**

- Ubuntu 22.04, 24.04 or 26.04 desktop (64-bit PC) and a user with `sudo` rights
- an NVIDIA graphics card (recommended; without one the simulation may be slow or fail)
- at least 20 GB of free disk space (the Docker image alone takes about 7.5 GB) and a good internet connection

Run the blocks in order, in a normal terminal. If you use conda, run `conda deactivate` first.

## 1. System packages

```bash
sudo apt update
sudo apt install -y ca-certificates curl git gnupg pipx python3-venv
```

Libraries the GUI window needs (without them it stops with a Qt "xcb" error):

```bash
sudo apt install -y libgl1 libglib2.0-0 libfontconfig1 libdbus-1-3 \
  libxkbcommon-x11-0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
  libxcb-render-util0 libxcb-xinerama0 libxcb-randr0 libxcb-shape0 \
  libxcb-xfixes0 x11-xserver-utils
```

The terminal app that the GUI's **Open Terminal** button uses (Ubuntu 26.04 comes with a different one; 22.04 and 24.04 already have it):

```bash
sudo apt install -y gnome-terminal
```

Optional: `graphviz` draws the workspace graphs. On an X11 desktop session, `wmctrl` and `x11-utils` save and restore
window layouts and `ffmpeg` records the screen; they do not work on Wayland.

```bash
sudo apt install -y graphviz wmctrl x11-utils ffmpeg
```

## 2. Docker

```bash
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}") stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt update
sudo apt install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker "$USER"
```

The last line lets you use Docker without `sudo`. It takes effect after the reboot in step 3.

## 3. NVIDIA driver

Skip the install line if `nvidia-smi` already prints a table with your graphics card.

```bash
sudo apt install -y ubuntu-drivers-common
sudo ubuntu-drivers install
```

Do not use the `.run` installer from the NVIDIA website; it breaks on kernel updates.

**Now reboot**, also if you skipped the driver:

```bash
sudo reboot
```

After the reboot, both of these must work without `sudo` and without an error:

```bash
nvidia-smi
docker run --rm hello-world
```

## 4. NVIDIA Container Toolkit

This lets Docker containers use the graphics card. Skip it if you have no NVIDIA card.

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list > /dev/null
sudo apt update
sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

Test it; it must print the same table as `nvidia-smi`:

```bash
docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi
```

## 5. The Mobipick Labs GUI

```bash
pipx ensurepath
pipx install mobipick-labs-docker-gui
```

On Ubuntu 24.04 and 26.04 with a Wayland session (the default), also install the window extension for the GNOME desktop. It lets the GUI save and restore window positions:

```bash
~/.local/bin/mobipick-labs-docker-gui --install-gnome-window-extension
```

**Log out and back in**, then start the GUI:

```bash
mobipick-labs-docker-gui
```

## 6. Setup wizard

The wizard opens by itself on the first start. You can also open it with **Tools > Setup Wizard**.

1. **Host Dependencies:** press **Run Checks**. If something is still missing, tick it, press **Copy Commands** and run them in a terminal.
2. **NVIDIA Container Toolkit:** press **Run GPU Test**. It must pass.
3. **Setup Guide:** choose what to set up:
   - **Pull public Mobipick images:** keep it ticked. This is all you need to run the simulation.
   - **Build a host-user development image:** for developers. Files you edit in the container then belong to your own user.
   - **Clone and build mobipick_labs from source:** for developers who want to change the code. The build took about 8 minutes on our test PC.
4. Go through the remaining pages with **Next**; the default values are fine. Press **Start Setup** and wait. The first image download can take a while.
5. **Setup Summary:** press **Test Simulation**. A Gazebo window with the robot must open. Then press **Finish Setup**.

## 7. Run the tables demo

1. Press **Roscore**.
2. Press **Sim** and wait until Gazebo shows the robot and the tables.
3. Press **RQt Tables** to give the robot tasks, and **RViz** to see what it plans.
4. Press **Tables Demo**.

Red button = stopped, yellow = starting or stopping, green = running. Press a green button to stop it. You choose the world (`moelk_tables` or `cic_tables`) at the top, before you start the simulation.

## Updating

Close the GUI, then:

```bash
pipx install --force mobipick-labs-docker-gui
docker pull ozkrelo/x_mobipick_labs:noetic-v2.0
```

## Troubleshooting

| Problem | What to do |
| --- | --- |
| `Could not load the Qt platform plugin "xcb"` | Install the libraries from step 1. |
| `permission denied` for the Docker socket | You are not in the `docker` group yet. Run the `usermod` line from step 2, then reboot. |
| `mobipick-labs-docker-gui: command not found` | Run `pipx ensurepath` and open a new terminal. |
| `could not select device driver` or `unknown runtime: nvidia` | Repeat step 4. |
| `nvidia-smi` fails after installing the driver | Reboot. If Secure Boot asked for a password during the install, choose **Enroll MOK** at the next boot. |
| A package mirror returns `403` while the development image is built | You have an old GUI version. Update it (see above) and run the wizard again. |
| Gazebo opens, but tables are missing or objects float | Stop **Sim** and start it again. |
| Something else | Look at the red lines in the log tab of the button you pressed, and send that log along with your question. |
