"""Per-ID read test via Gateway. Stop robotd first."""
import sys
import agent

agent.Ctx.config, agent.Ctx.cfg_path = agent.load_config("~/robot/active.toml")
ids, imu = agent.joint_list()
rounds = int(sys.argv[1]) if len(sys.argv) > 1 else 300
with agent.bus_session() as bus:
    for sid in ids:
        failed = sum(bus.pos(sid) is None for _ in range(rounds))
        data = bus.read(sid, 62, 4)
        status = f"{data[0]/10} V {data[1]} °C status {data[3]:#x}" if data else "missing"
        print(f"ID {sid}: timeout {failed}/{rounds}, {status}")
    if imu:
        print("PDB seq", list(bus.motion().seq))
