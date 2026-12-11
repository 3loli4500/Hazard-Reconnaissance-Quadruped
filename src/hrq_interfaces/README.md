# hrq_interfaces

The only custom messages in HRQ (SyRS "Custom messages"). Everything else uses standard
messages (`sensor_msgs`, `vision_msgs`, `geometry_msgs`, `visualization_msgs`). This is the only
package the others may depend on in code (SYS-MOD-02).

## Messages

| Message | Used on | Content |
|---|---|---|
| `Hazard` | inside `HazardArray` | ID, class name, position (map frame), confidence, observation count, first and last seen time |
| `HazardArray` | `/hrq/hazards` | header (map frame) + list of confirmed hazards |
| `SafetyStatus` | `/hrq/safety/status` | state (`CLEAR`, `BLOCKED`, `ESTOP`, `STALE`) and the nearest hazard's ID and distance |

`STALE` means hazard data stopped arriving for longer than the timeout, so forward motion is
blocked even though no hazard is known to be ahead (SYS-SAF-03).

```bash
ros2 interface show hrq_interfaces/msg/HazardArray
```

## Topics and parameters
None: this package only defines messages.
