# systemd units for the VM (robodev)

The VM runs the navigation side headless; the Pi runs `robot.launch.py` (drivers, EKF, twist_mux,
safety filter, joystick). Viewing: Lichtblick on the Mac through an SSH tunnel.

| Unit | Runs | Moves the robot? | Enabled at boot |
|---|---|---|---|
| `bungy-foxglove-bridge` | foxglove_bridge on 127.0.0.1:8765 | no | yes |
| `bungy-mapping` | slam_toolbox (`mapping.launch.py robot:=false`) | no (you drive with the joystick) | no |
| `bungy-navigation` | slam_toolbox + Nav2 (`navigation.launch.py slam:=true robot:=false`) | only when it gets a goal | no |
| `bungy-exploration` | slam_toolbox + Nav2 + explorer (`exploration.launch.py robot:=false`) | **yes, right away** | never |

The three bungy-mapping/navigation/exploration units conflict with each other: starting one stops the others.
None of them restarts by itself.

## Install

    ./build.sh core && ./build.sh robot
    sudo cp systemd/bungy.default /etc/default/bungy        # then set BUNGY_REPO
    sudo cp systemd/bungy-*.service /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl enable --now bungy-foxglove-bridge

## Use

    sudo systemctl start bungy-exploration     # the robot starts exploring
    sudo systemctl stop bungy-exploration
    journalctl -fu bungy-exploration

Viewer on the Mac (`~/.ssh/config`: `Host robodev` / `HostName robodev.cyberdns.org` / `User david` /
`LocalForward 8765 localhost:8765`): `ssh -N robodev`, then Lichtblick -> Foxglove WebSocket ->
`ws://localhost:8765`.
