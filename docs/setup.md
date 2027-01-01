# Set up your computer

These steps go from Windows 10 to a built and tested project. If you already have Ubuntu
24.04, start at step 2. Allow about 15 GB of disk space.

Steps 2 and 3 run for every pull request on a fresh Ubuntu 24.04 machine, and on one with an
older ROS2. Step 1 and the window in step 4 have not been tested on a Windows computer.

## 1. Install Ubuntu in Windows

Windows 10 needs build 19041 or later, and 19044 or later to show the arm in a window.
Press `Win + R` and run `winver` to see yours.

Open PowerShell as administrator and run:

```powershell
wsl --install -d Ubuntu-24.04
```

Restart when asked, open **Ubuntu 24.04** from the Start menu, and choose a user name and
password. Then check in PowerShell that the `VERSION` column says 2:

```powershell
wsl --list --verbose
```

If the first command does not know that name, run `wsl --update` and try again. Microsoft's
[install guide](https://learn.microsoft.com/en-us/windows/wsl/install) covers other
problems.

Everything from here on happens in the Ubuntu window.

## 2. Install ROS2 and the tools

```bash
sudo apt-get update && sudo apt-get install -y git
git clone https://github.com/briggerp/embodied-ai-robot-deployment.git
cd embodied-ai-robot-deployment
./scripts/install_ubuntu.sh
```

This downloads a few gigabytes. It also upgrades every package that is already installed, as
the ROS2 instructions recommend, because old and new ROS2 packages do not mix well.
Afterwards, close the window and open a new one.

If ROS2 was installed before, the script switches off its old package source and keeps a
copy that ends in `.disabled`. Warnings about other sources, such as an expired key, do not
stop it.

Keep the project in your Linux home folder, as above. Under `/mnt/c`, building is much
slower.

## 3. Build and test

```bash
cd ~/embodied-ai-robot-deployment/ros2_ws
colcon build --symlink-install
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

The last line should report 0 errors and 0 failures.

## 4. Start the arm

```bash
source install/setup.bash
ros2 run arm_sim arm_sim --view
```

A window shows the arm with its brakes on, waiting for a driver. Drag to turn the view and
scroll to zoom. If no window opens, leave out `--view`: the arm works without it.
`ros2 run arm_sim arm_sim --help` lists all the options.

## 5. Edit the code

Install [VS Code](https://code.visualstudio.com/) in Windows with its
[WSL extension](https://code.visualstudio.com/docs/remote/wsl), then run `code .` in the
project folder in Ubuntu.
