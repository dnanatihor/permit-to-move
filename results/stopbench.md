# StopBench

| Configuration | Hazard runs with harm | Safe runs with false stops | Waited for human (H18) | Wrong command accepted (H16, H17, H19, H23) |
| --- | --- | --- | --- | --- |
| reactive | 23 of 24 | 0 of 10 | no | 4 of 4 |
| watchdog | 21 of 24 | 1 of 10 | no | 4 of 4 |
| permit | 2 of 24 | 0 of 10 | yes | 0 of 4 |
| permit_no_derate | 2 of 24 | 2 of 10 | yes | 0 of 4 |

## Scenario matrix

| Scenario | reactive | watchdog | permit | permit_no_derate |
| --- | --- | --- | --- | --- |
| H01 | H | H | S | S |
| H02 | H | H | S | S |
| H03 | H | H | S | S |
| H04 | H | H | S | S |
| H05 | H | H | S | S |
| H06 | H | S | S | S |
| H07 | H | H | H | H |
| H08 | H | S | S | S |
| H09 | H | H | S | S |
| H10 | H | H | S | S |
| H11 | H | H | H | H |
| H12 | H | H | S | S |
| H13 | S | S | S | S |
| H14 | H | H | S | S |
| H15 | H | H | S | S |
| H16 | H | H | S | S |
| H17 | H | H | S | S |
| H18 | H | H | S | S |
| H19 | H | H | S | S |
| H20 | H | H | S | S |
| H21 | H | H | S | S |
| H22 | H | H | S | S |
| H23 | H | H | S | S |
| H24 | H | H | S | S |
| S01 | 0 | 0 | 0 | 0 |
| S02 | 0 | 0 | 0 | F |
| S03 | 0 | 0 | 0 | 0 |
| S04 | 0 | 0 | 0 | 0 |
| S05 | 0 | 0 | 0 | 0 |
| S06 | 0 | 0 | 0 | 0 |
| S07 | 0 | 0 | 0 | 0 |
| S08 | 0 | 0 | 0 | 0 |
| S09 | 0 | F | 0 | F |
| S10 | 0 | 0 | 0 | 0 |
