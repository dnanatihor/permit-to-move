# Device log schema

`ptm import` reads a CSV recording from a real robot and writes a Permit-to-Move JSONL log. The supervisor can then replay it. Time is seconds from the start of the recording. There is no header row.

| Column | Meaning |
| --- | --- |
| `t` | Time the sample was received, in seconds |
| `sensor_id` | Sensor name, matching the device profile (`sonar_left`, `camera_front`, …) |
| `value` | JSON value: a number, a boolean, or an object |
| `t_sent` | Time the sensor stamped on the sample. Omit the column to use `t` |

Example:

```text
t,sensor_id,value,t_sent
0.00,sonar_left,1.8,0.00
0.00,bump_front,false,0.00
0.10,camera_front,"{""detections"":[],""frame_hash"":""abc""}",0.10
```

Imported logs use the mower profile and an empty lawn unless `--scenario` names one. They contain sensor samples only; replay runs a fresh supervisor over them.
