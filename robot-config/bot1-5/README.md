# Bot 1.5 robot configuration (21514-B-RC)

Hardware configuration file pulled from the Control Hub's `/sdcard/FIRST/` over ADB on
2026-12-07. It is a byte-for-byte copy (checksum matched on pull).

| File | Saved on robot | Notes |
| --- | --- | --- |
| `bot1-5.xml` | 2026-12-06 15:55 | **Active on the robot when pulled.** Newest file; includes the `pollenFullLight` servo (Control Hub servo port 5). |

Older files left on the robot and not copied here: `bot1-5.before-light.bak` (the same without
`pollenFullLight`), `bot1-5backup.xml` (early, no intake), `FTC2026-2027.xml`, `hiveStateTest.xml`,
`intake test1 2026.xml`.

This is a backup only. Nothing in the build reads this folder, so editing the file here does not
change the robot.

## Re-pulling

```sh
adb connect 192.168.43.1:5555
adb pull -a /sdcard/FIRST/bot1-5.xml robot-config/bot1-5/
```

The active configuration name is in the app's preferences:

```sh
adb shell 'run-as com.qualcomm.ftcrobotcontroller cat shared_prefs/com.qualcomm.ftcrobotcontroller_preferences.xml' | grep pref_hardware_config_filename
```

## Restoring

```sh
adb push robot-config/bot1-5/bot1-5.xml /sdcard/FIRST/
```

Then pick it under Configure Robot on the Driver Station and activate it.
