#!/usr/bin/env python3
"""A new nominal thrust curve of the landing motor -> everything the rocket needs.

    python3 tools/update_motor.py --curve static_fire.csv --propellant 0.281 [--gross 2.86]

does, in this order:

  1. LandSim_Light: motor_curve.py install (the simulation, its GUI and exports use it)
     and tools/vehicle_daidalos.json, the rocket the flight tables are made for
  2. tools/gen_guidance_tables.py: motor table, ignition band, HIL numbers, test vectors
  3. ariadna_params.h: defaults of g.mass_*, g.motor_ns and the fitted gains
  4. the sketches' copies of the headers

Without --curve it re-does 2-4 for the motor LandSim_Light has installed now (run it after
refitting the gains with `python tvc_sim.py --tune`). Afterwards:

  cd test && make check;  tools/arduino_build.sh;  flash Master AND Navigation.

The Master notices that the table in its flash was made for the old motor and takes the new
ignition band, propellant mass, thrust scale and nozzle gains by itself; trims and
calibrations stay. Check it in the GUI and press "Ulozit do flash".
"""
import argparse
import json
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def run(cmd, cwd):
    print("$", " ".join(cmd), flush=True)
    r = subprocess.run(cmd, cwd=cwd)
    if r.returncode:
        sys.exit(f"stopped: exit code {r.returncode}")


def set_default(src, key, value):
    """X(id, NAME, "key", <default>, ...: replace the default."""
    rx = re.compile(r'(X\(\s*\d+,\s*\w+,\s*"' + re.escape(key) + r'",\s*)([-\d.eE]+f)')
    lit = f"{float(value):.7g}"
    if "." not in lit and "e" not in lit:
        lit += ".0"
    new, n = rx.subn(lambda m: m.group(1) + lit + "f", src)
    if n != 1:
        sys.exit(f"ariadna_params.h: '{key}' found {n} times")
    return new


def sync_copies(root):
    """The SYNC_PAIRS of test/Makefile, without needing make (Windows)."""
    mk = open(os.path.join(root, "test", "Makefile"), encoding="utf-8").read()
    var = {"V2": "../Ariadna_V2"}
    for name in ("NAV_DIR", "EX_DIR", "GUIDANCE_SRC", "SFL_DIR"):
        var[name] = re.search(rf"^{name}\s*=\s*(\S+)", mk, re.M).group(1)
    block = re.search(r"^SYNC_PAIRS = \\\n(.*?)\n\n", mk, re.M | re.S).group(1)

    def full(p):
        while "$(" in p:
            p = re.sub(r"\$\((\w+)\)", lambda m: var[m.group(1)], p)
        return os.path.normpath(os.path.join(root, "test", p))
    n = 0
    for pair in block.replace("\\", " ").split():
        src, dst = (full(p) for p in pair.split(":"))
        data = open(src, "rb").read()
        if not os.path.exists(dst) or open(dst, "rb").read() != data:
            with open(dst, "wb") as fh:
                fh.write(data)
            n += 1
    print(f"synced {n} header copies into the sketches")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--curve", help=".csv .txt .eng .rse .json: time [s], thrust [N]")
    ap.add_argument("--propellant", type=float, help="consumed propellant [kg]")
    ap.add_argument("--gross", type=float, help="gross mass with the new motor [kg]")
    ap.add_argument("--name", help="what to call the motor")
    ap.add_argument("--sim", default=os.path.join(ROOT, "..", "LandSim_Light"))
    ap.add_argument("--root", default=ROOT, help=argparse.SUPPRESS)
    args = ap.parse_args()
    sim, root = os.path.abspath(args.sim), os.path.abspath(args.root)
    if not os.path.exists(os.path.join(sim, "motor_curve.py")):
        sys.exit(f"{sim}: no motor_curve.py there - give --sim, or git pull LandSim_Light")

    if args.curve:
        cmd = [sys.executable, "motor_curve.py", "install", os.path.abspath(args.curve)]
        if args.propellant:
            cmd += ["--propellant", str(args.propellant)]
        if args.name:
            cmd += ["--name", args.name]
        run(cmd, sim)
    vehicle = os.path.join(root, "tools", "vehicle_daidalos.json")
    if not os.path.exists(vehicle):
        vehicle = os.path.join(ROOT, "tools", "vehicle_daidalos.json")
    if args.curve or args.gross:
        with open(vehicle, encoding="utf-8") as fh:
            veh = json.load(fh)
        if args.curve:
            sys.path.insert(0, sim)
            import motor_curve
            nominal = motor_curve.load_nominal(os.path.join(sim, motor_curve.NOMINAL))
            veh["motor"] = args.name or os.path.splitext(os.path.basename(args.curve))[0]
            veh["motor_curve"] = nominal["curve"]
            veh["propellant"] = nominal["propellant_mass_kg"]
            veh["_MOTOR"] = "installed by tools/update_motor.py from " + os.path.basename(args.curve)
        if args.gross:                      # the inertia is given at the gross mass
            veh["mmoi_transverse"] = round(veh["mmoi_transverse"] * args.gross / veh["gross_mass"], 5)
            veh["gross_mass"] = args.gross
        with open(vehicle, "w", encoding="utf-8") as fh:
            json.dump(veh, fh, indent=1, ensure_ascii=False)
            fh.write("\n")
        print("wrote", vehicle)
    gen = [sys.executable, os.path.join(ROOT, "tools", "gen_guidance_tables.py"),
           "--sim", sim, "--root", root, "--landsim-vehicle", vehicle]
    run(gen, root)

    tbl = open(os.path.join(root, "Ariadna_V2", "common", "guidance_tables.h"),
               encoding="utf-8").read()

    def num(name):
        return float(re.search(rf"#define {name}\s+([-\d.eE]+)f", tbl).group(1))
    path = os.path.join(root, "Ariadna_V2", "common", "ariadna_params.h")
    src = open(path, encoding="utf-8").read()
    for key, name in (("g.mass_gross_kg", "DG_M_GROSS"), ("g.mass_prop_kg", "DG_M_PROP"),
                      ("g.motor_ns", "DG_I_TOTAL"),
                      ("g.wn_tvc", "DG_WN_TVC"), ("g.zeta_tvc", "DG_ZETA_TVC"),
                      ("g.sched_tvc", "DG_SCHED_TVC"), ("g.wn_fin", "DG_WN_FIN"),
                      ("g.zeta_fin", "DG_ZETA_FIN"), ("g.sched_fin", "DG_SCHED_FIN"),
                      ("g.roll_gain", "DG_ROLL_GAIN"),
                      ("g.cd_body", "DG_CD_BODY"), ("fin.max_deg", "DG_FIN_MAX_DEG"),
                      ("g.ign_delay_pad_s", "DG_IGN_DELAY_PAD"),
                      ("g.fin_dcd_zero", "DG_FIN_CD_ZERO"),
                      ("g.fin_dcd_brake", "DG_FIN_CD_BRAKE")):
        src = set_default(src, key, num(name))
    with open(path, "w", encoding="utf-8", newline="") as fh:
        fh.write(src)
    print("wrote", path)
    sync_copies(root)
    no_band = re.search(r"DG_IGN_HMAX\[\d+\] = \{(.*?)\}", tbl, re.S).group(1)
    ok = [i for i, v in enumerate(re.findall(r"([-\d.]+)f", no_band)) if float(v) > 0.0]
    if not ok:
        sys.exit("!! NO fall speed has an ignition band: this motor cannot land this rocket")
    print(f"motor {num('DG_PEAK_THRUST'):.0f} N, {num('DG_BURN_T'):.2f} s, "
          f"{num('DG_I_TOTAL'):.0f} N.s; band up to |vz| = "
          f"{num('DG_IGN_VZ0') + num('DG_IGN_DVZ') * ok[-1]:.0f} m/s")
    print("next: cd test && make check; build; flash Master and Navigation")


if __name__ == "__main__":
    main()
