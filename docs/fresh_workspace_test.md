# Fresh-workspace test checklist

A teammate who did not write the README should carry this out on their own machine or clean VM.

- [ ] Confirm the operating system and ROS distribution; record version and date.
- [ ] Clone from the actual GitHub URL into a new workspace. Follow only the README.
- [ ] Install dependencies with rosdep. Record missing packages or unexpected manual fixes.
- [ ] Run `colcon build --symlink-install`; save its outcome.
- [ ] Source the workspace; check `ros2 pkg prefix tiago_patrol`.
- [ ] Run the documented offline analysis and tests; confirm the table exactly.
- [ ] Launch the method with both robots. Confirm active controllers, advancing /clock and independent TF/sensor topics.
- [ ] Confirm the robots receive different randomized waypoint orders. Observe verified arrivals; retain failed attempts.
- [ ] Run the baseline and method headless. Check CSVs, `PATROL FINISHED` counts and summary output.
- [ ] Record whether the complete patrol finished and any failure messages. Do not call a partial run successful.
- [ ] Update README commands based on the teammate's actual experience.
- [ ] Confirm each member has pushed their own genuine commits under their own accounts.
- [ ] Confirm demo video URL (if made), and test GitHub access with the instructor's account.

Jazzy requires a modern Gazebo migration. Record the result of a Jazzy package-only build separately from the Humble launch test; a package-only build is not a successful Jazzy simulation.

Verification status: offline route and evaluation tests passed; an independent fresh-workspace ROS/Gazebo runtime test has not been performed.

## Jazzy packaging check (not a runtime test)

The repository includes a GitHub Actions workflow that will attempt the package-only build on ROS 2 Jazzy when pushed. It has not run yet. A manual check on clean Ubuntu 24.04 with Jazzy already installed is:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-rosdep
mkdir -p ~/jazzy_patrol_check/src
cd ~/jazzy_patrol_check
read -rp 'GitHub clone URL: ' REPO_URL
git clone "$REPO_URL" src/tiago_patrol
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source install/setup.bash
ros2 pkg prefix tiago_patrol
cd src/tiago_patrol
python3 -m unittest discover -s tests -v
```

The Classic simulation launch deliberately refuses to start on Jazzy, so this does not satisfy a requirement to run the complete simulation on Jazzy.
