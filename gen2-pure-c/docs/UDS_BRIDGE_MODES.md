# VCU UDS diagnostic bridge modes

Application version: `v2027.01.02.0`  
Base source: default branch `main` at `v2027.01.01.1`  
Approval: Wen Han, 2027-01-02 19:19 Asia/Shanghai

The diagnostic bridge in `vcu_uds_bridge.c` forwards ISO 14229 UDS between the
tester on `CAN_CTRL_A` and a downstream ECU on `CAN_CTRL_B..F`. The previous
single mode locked the whole bridge to workshop conditions because the same
path also forwarded writes and flashing. This change splits that path into two
modes.

## How the two modes are selected

Existing flash/write tools keep the original routine IDs and option records.

| Mode | Named preset | Generic channel | Option record |
|---|---|---|---|
| Flash / write | `0x31 01/02/03 F0 B0` | `0x31 01/02/03 F0 B1` | Unchanged from the previous bridge |
| Read-only | `0x31 01/02/03 F0 B2` | `0x31 01/02/03 F0 B3` | Same encoding as `F0 B0` / `F0 B1` |

- `F0 B0` / `F0 B2` start payload: `[target]` or `[target, lease_hi, lease_lo]`.
- `F0 B1` / `F0 B3` start payload: 10-byte channel/ID/flags record, optional 2-byte lease.
- `0x31 02` stops the active bridge. `0x31 03` returns the existing 3-byte status
  `[state, target_index, last_abort]`.

Both modes still require Extended Diagnostic Session (`0x10 03`) and Security
Access Level 1 (`0x27 01/02`) to open. Those gates control who may talk to a
downstream ECU. They are independent of vehicle motion.

## Flash / write mode (`F0 B0`, `F0 B1`)

Safety contract is unchanged:

- Entry and continuous operation require `|speed| <= 0.5 km/h`, Neutral/Park,
  EPB applied, and no propulsion request.
- While active, `vcu_main.c` forces every motor command to 0 Nm and disables drive.
- All UDS services are forwarded, including writes and flashing.

## Read-only mode (`F0 B2`, `F0 B3`)

- May be opened and kept active while the vehicle is driving.
- Does not require standstill, Neutral/Park, or EPB.
- Does not force torque to 0 Nm and does not disable drive.
- Lease timeout, S3 timeout, and VCU-own UDS ID protection still apply.

### Forwarded service allowlist

Only these downstream SIDs are forwarded:

| SID | Service | Why it is allowed |
|---|---|---|
| `0x19` | ReadDTCInformation | Read DTCs |
| `0x22` | ReadDataByIdentifier | Read DIDs |
| `0x23` | ReadMemoryByAddress | Read memory; does not change the ECU |
| `0x24` | ReadScalingDataByIdentifier | Read scaling data |
| `0x3E` | TesterPresent | Keep the downstream session alive |

ISO-TP Flow Control is always forwarded. Consecutive Frames are forwarded only
when the matching Single Frame or First Frame SID was accepted.

Routine Control needed to open, query, and close read-only mode is addressed to
the VCU (`0x18DA27F1`) as `F0 B2` / `F0 B3`. Those frames are never forwarded.

### Rejected services

Any other SID is consumed, not forwarded, and answered on the target response
ID with `7F <SID> 31`. This includes, at minimum:

- `0x10` DiagnosticSessionControl (can enter programming session)
- `0x11` ECUReset
- `0x14` ClearDiagnosticInformation
- `0x27` SecurityAccess
- `0x28` CommunicationControl
- `0x2A` ReadDataByPeriodicIdentifier
- `0x2C` DynamicallyDefineDataIdentifier
- `0x2E` WriteDataByIdentifier
- `0x2F` InputOutputControlByIdentifier
- `0x31` RoutineControl addressed to the downstream ECU
- `0x34` / `0x35` / `0x36` / `0x37` / `0x38` upload, download, and file transfer
- `0x3D` WriteMemoryByAddress
- `0x83` / `0x84` / `0x85` / `0x86` / `0x87`

## Compatibility

`0x31 01/02/03 F0 B0` and `F0 B1` keep the previous flash/write behaviour,
status layout, NRC codes, and option-record lengths. Existing tools do not need
to change. Read-only access is a new routine pair, so a tool that wants to read
while driving must send `F0 B2` or `F0 B3`.

## Version note

The public default branch used for this change is `v2027.01.01.1`. EP1-3 is
reported to run `v2027.01.02.4`, which is not present in this repository. This
work is versioned `v2027.01.02.0` on top of the public tree. No vehicle was
flashed.
