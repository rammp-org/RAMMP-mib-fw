"""Dump settings for each motor channel listed in MIB status, using read-only SDOs."""
import json

from newchair_leg import mappings, sdo, status


def dump():
    st = status()
    out = {}
    for leg, (node, channel) in enumerate(mappings(st)):
        if node not in out:
            out[node] = {
                "node": node,
                "supported_modes_6502": sdo(node, 0x6502),
                "heartbeat_consumer_1016_1": sdo(node, 0x1016, 1),
                "battery_dV?_2018": sdo(node, 0x2018, 0, 2),
            }
        off, sub = channel * 0x800, channel + 1
        out[node][f"M{sub}"] = {
            "leg": st["legs"][leg]["name"],
            "position_6064": sdo(node, 0x6064 + off, signed=True),
            "statusword_6041": sdo(node, 0x6041 + off, 0, 2),
            "window_6067": sdo(node, 0x6067 + off),
            "swlimit_607D": [sdo(node, 0x607D + off, i, signed=True) for i in (1, 2)],
            "profile_vel_6081": sdo(node, 0x6081 + off),
            "pos_pid_P_I_D_MaxI_db_min_max": [
                sdo(node, 0x203F + channel, i, signed=i >= 6) for i in range(1, 8)
            ],
            "vel_pid_P_I_D_QPPS": [sdo(node, 0x2037 + channel, i) for i in range(1, 5)],
            "encoder_mode_205B": sdo(node, 0x205B, sub, 1),
            "pwm_2030": sdo(node, 0x2030, sub, 2, signed=True),
            "current_x10mA_2031": sdo(node, 0x2031, sub, 2, signed=True),
            "fault_reaction_605E": sdo(node, 0x605E + off, 0, 2, signed=True),
        }
    return out


if __name__ == "__main__":
    result = dump()
    print(json.dumps(result, indent=1))
    with open("/tmp/newchair_dump.json", "w") as output:
        json.dump(result, output, indent=1)
