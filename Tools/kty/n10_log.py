#!/usr/bin/env python3
"""Read an unarmed PX4 ULog, report N10 transport, fix and KTY bench evidence. No coordinates printed."""
import argparse
import collections
import json

from pyulog import ULog


def packets(data):
    count = collections.Counter()
    i = 0
    while True:
        i = data.find(b'\xac\x62', i)
        if i < 0 or i + 8 > len(data):
            return dict(count)
        size = int.from_bytes(data[i + 4:i + 6], "little")
        end = i + 6 + size
        if end + 2 > len(data):
            i += 1
            continue
        a = b = 0
        for x in data[i + 2:end]:
            a = (a + x) & 255
            b = (b + a) & 255
        if data[end:end + 2] != bytes((a, b)):
            count["bad_checksum_or_log_gap"] += 1
            i += 1
            continue
        count["%02x/%02x/%d" % (data[i + 2], data[i + 3], size)] += 1
        i = end + 2


def inspect(path):
    names = ["gps_dump", "sensor_gps", "kty_gnss_pvt", "vehicle_attitude",
             "vehicle_local_position", "debug_array", "vehicle_status", "vehicle_imu"]
    u = ULog(path, message_name_filter_list=names)
    result = {"ulog_dropouts": len(u.dropouts), "parameters": {
        k: u.initial_parameters.get(k) for k in ("KTY_N10_CFG", "GPS_1_CONFIG", "SER_GPS1_BAUD", "KTY_PVT_STD_ID",
                                                "SDLOG_MODE", "GPS_DUMP_COMM", "IMU_INTEG_RATE")}}
    raw = bytearray()
    rows = []
    for topic in u.data_list:
        d = topic.data
        name = topic.name
        ts = d["timestamp"]
        item = {"name": name, "instance": topic.multi_id, "rows": len(ts)}
        if name in ("gps_dump", "sensor_gps", "kty_gnss_pvt"):
            ii = [i for i, dev in enumerate(d["device_id"]) if int(dev) == 0xae0015]
            if not ii:
                continue
            item["n10_rows"] = len(ii)
            if name == "gps_dump":
                for i in ii:
                    n = int(d["len"][i])
                    if n <= 79:
                        raw.extend(int(d["data[%d]" % j][i]) for j in range(n))
            elif name == "sensor_gps":
                valid = [i for i in ii if d["fix_type"][i] == 3 and d["vel_ned_valid"][i]]
                item.update(max_sv=max(int(d["satellites_used"][i]) for i in ii),
                            valid_3d=len(valid), first_3d_s_from_first_report=(
                                (int(ts[valid[0]]) - int(ts[ii[0]])) / 1e6 if valid else None),
                            max_gap_us=max((int(ts[b])-int(ts[a]) for a, b in zip(ii, ii[1:])), default=None))
            else:
                item["receiver_end_markers"] = sum(not d["has_pvt"][i] for i in ii)
                item["epochs"] = len({int(d["receiver_epoch"][i]) for i in ii})
                if "pdop_raw" in d:
                    pdop = [int(d["pdop_raw"][i]) for i in ii if d["has_pvt"][i]
                            and d["fix_type"][i] == 3 and 0 < d["pdop_raw"][i] < 65535]
                    item["pdop_raw_range"] = [min(pdop), max(pdop)] if pdop else None
        elif name == "vehicle_local_position":
            for key in ("xy_valid", "z_valid", "heading_good_for_control"):
                item[key] = int(sum(d[key]))
        elif name == "vehicle_imu":
            item["gyro_dt_us_top3"] = collections.Counter(map(int, d["delta_angle_dt"])).most_common(3)
        elif name == "debug_array":
            ii = [i for i, k in enumerate(d["id"]) if k == 743]
            if not ii:
                continue
            item["bench_status_samples"] = dict(collections.Counter(int(d["data[0]"][i]) for i in ii))
            item["max_eso_counter"] = max(int(d["data[1]"][i]) for i in ii)
        rows.append(item)
    result["topics"] = rows
    result["absent_or_unmatched"] = sorted(set(names) - {x["name"] for x in rows})
    result["logged_ac62_frames"] = packets(raw)
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("ulog")
    print(json.dumps(inspect(ap.parse_args().ulog), indent=2))
