# Go2 bringup

The root wrappers in `scripts/` are stable operator entry points:

```bash
bash scripts/start_mapping.sh
bash scripts/start_navigation.sh
bash scripts/check_system.sh
bash scripts/stop_all.sh
```

Production mapping is owned end-to-end by the authenticated Web console. The
`start_mapping.sh` wrapper fails closed to prevent a second process owner.

Navigation validates the active schema-2 PCT bundle, starts Livox, FAST-LIO2, odom bridge, 3D localization and SCAN in that order, and leaves SCAN frozen. The runtime check covers bundle hash, PCT route tool, TF, SCAN nodes, freeze state, unique `/cmd_vel` publisher, sender/gateway ACK, authorization and e-stop.

Stop publishes freeze, revokes navigation authorization and sends zero before stopping owned process groups. Web, sender, gateway and time services remain available for diagnosis.

Installers copy unit files only; they do not enable, start, stop or restart services.
