# desenho_caneta.py - SUTURA
# Teste de desenho com a caneta no suporte novo, sobre papel plano (Niryo Ned 1, software 3.1.1, PyNiryo 1.0.5).
# Sucessor do teste_zigzag.py: mesma logica de altura (descer ate encostar e registrar), mas SEM garra,
# com plano calibrado em 5 pontos, figuras (quadrado, retangulo, triangulo, circulo, zigue-zague com e sem
# corte, padrao de medicao) e resumo de cada run.
#
# Como rodar (PowerShell):
#   python desenho_caneta.py          robo real
#   python desenho_caneta.py --sim    robo falso com operador automatico (testa o fluxo inteiro sem hardware)
#   python desenho_caneta.py --sim-manual   robo falso, com o operador digitando as teclas (para treinar)
#
# REGRA FIXA: a garra NAO abre nem fecha nem muda de velocidade em nenhum passo. Qualquer chamada de
# garra e bloqueada pelo script antes de chegar ao robo (e contada no log). O braco e o punho se movem
# normalmente (todas as juntas, inclusive o giro da J6 para o yaw acompanhar a base).
#
# Parada: Ctrl+C, ou a tecla p / Esc entre dois movimentos (Windows). A PyNiryo 1.0.5 NAO tem funcao de
# stop: o movimento em curso termina e so entao o script sobe. PARADA IMEDIATA = BOTAO FISICO / FONTE.
#
# Unidades: mm e rad na tela e no CONFIG. A conversao para m e feita so na fronteira com a PyNiryo.
# Eixos: x = para longe da base do robo, y = para a esquerda vista da base, z = para cima (CONFIRMAR com um jog).
# Texto sem acentos de proposito (console do Windows).

import argparse
import collections
import csv
import datetime
import json
import math
import os
import socket
import sys
import threading
import time
from dataclasses import dataclass, field, asdict

import numpy as np

try:
    import msvcrt            # so existe no Windows
except ImportError:
    msvcrt = None

SCRIPT_VERSION = "1.0"


# ----------------------------------------------------------------------------
# CONFIG. Tudo que nao foi medido ainda esta marcado CONFIRMAR.
# ----------------------------------------------------------------------------
@dataclass
class Config:
    ip: str = "169.254.200.200"
    port: int = 40001

    # velocidades (% da maxima do braco). A garra nunca e tocada.
    speed_air: int = 30
    speed_contact: int = 15
    read_wait_s: float = 1.5                 # espera so nas medicoes (calib C3: assenta em ate 1.5 s)

    # orientacao de desenho
    roll: float = 0.0
    pitch: float = 1.50
    yaw_offset: float = 0.0                  # yaw = atan2(y, x) + yaw_offset
    yaw_mode: str = "tangent"                # "tangent" = atan2(y, x)+offset | "fixed" = yaw_fixed
    yaw_fixed: float = 0.0

    # area de desenho (base, mm) e centro padrao das figuras
    area_x: tuple = (180.0, 300.0)
    area_y: tuple = (-90.0, 90.0)
    center: tuple = (240.0, 0.0)
    box_margin_mm: float = 8.0               # tolerancia fora da area (pre-ponto de 5 mm, deslocamento do TCP)

    # alturas (mm, base)
    z_init_mm: float = 150.0                 # altura inicial padrao (Enter aceita)
    z_safe_mm: float = 180.0                 # CONFIRMAR: altura segura da primeira subida (z=180 foi a grade do C4)
    z_floor_mm: float = 40.0                 # CONFIRMAR: piso absoluto antes de o plano existir
    z_ceiling_mm: float = 250.0              # teto de trabalho (caixa 6A)
    touch_start_margin_mm: float = 50.0      # a descida de toque nunca sobe acima de z_init + isto

    # contato (mm)
    travel_clear_mm: float = 15.0            # z de deslocamento = plano + 15
    touch_clear_mm: float = 8.0              # folga entre toques seguidos (zigue-zague) = plano + 8
    pre_air_mm: float = 5.0                  # altura do pre-ponto sobre o plano
    pre_dist_mm: float = 5.0                 # pre-ponto a (x - 5, y - 5): chega por +x/+y (C4: erro 0.13 mm)
    max_below_mm: float = 2.0                # z nunca abaixo de plano - 2
    press_mm: float = 0.5                    # contato = plano - 0.5 (menu: tecla u)
    zig_extra_mm: float = 0.5                # zigue-zague 0.5 mm abaixo da incisao

    # discretizacao e trajetoria
    traj_step_mm: float = 1.0                # pontos a cada 1 mm
    seg_fallback_mm: float = 5.0             # fallback: move_linear_pose a cada 5 mm
    traj_order: tuple = ("poses", "poses_and_joints")   # execute_trajectory_from_poses[_and_joints]
    traj_ik_every: int = 10                  # checa IK a cada N pontos de uma trajetoria (e no ultimo)

    # figuras (mm)
    side_range: tuple = (1.0, 100.0)
    circle_r_range: tuple = (1.0, 50.0)
    incision_default: float = 60.0
    incision_max: float = 100.0
    incision_min: float = 10.0
    zig_spacing: float = 5.0                 # LinearPatternGenerator.spacing_mm
    zig_margin: float = 3.0                  # LinearPatternGenerator.margin_mm
    zig_entry_offset: float = 4.0            # LinearPatternGenerator.entry_offset_mm (entrada +4, saida -4)
    meas_cross_mm: float = 10.0
    meas_spacing_mm: float = 40.0
    meas_n: int = 3
    register_vertices: bool = True           # para e le a pose (1.5 s) em cada vertice registrado (menu: tecla v)

    # TCP horizontal (mm, no referencial do yaw: u = ao longo da direcao do yaw, v = lateral)
    tcp_u_mm: float = 0.0
    tcp_v_mm: float = 0.0
    tcp_rot_deg: float = 60.0
    tcp_clear_mm: float = 10.0
    tcp_warn_mm: float = 15.0                # CONFIRMAR: offset horizontal acima disto pede confirmacao

    # plano
    tilt_warn_deg: float = 1.0               # CONFIRMAR
    resid_warn_mm: float = 0.5               # CONFIRMAR

    # limites de junta para alvos (rad), tabela de limites (J3 min atualizado para -1.30)
    joint_limits: list = field(default_factory=lambda: [
        (-2.80, 2.80), (-1.73, 0.60), (-1.30, 1.39), (-1.99, 1.99), (-1.82, 1.82), (-2.43, 2.43)])
    joint_tol: float = 1e-6

    # temperaturas
    motor_warn: float = 55.0
    motor_abort: float = 65.0
    rpi_warn: float = 70.0
    rpi_abort: float = 75.0

    # tempos limite por chamada ao robo (s) e checagens
    t_read_s: float = 5.0
    t_move_s: float = 30.0
    t_traj_s: float = 120.0
    t_calib_s: float = 120.0
    hw_check_every_moves: int = 40
    latency_n: int = 20
    connect_tries: int = 3
    connect_wait_s: float = 2.0


class SafetyError(Exception):
    pass


class PanicStop(Exception):              # tecla p / Esc entre movimentos
    pass


class QuitRun(Exception):
    pass


class CancelStep(Exception):             # 'q' dentro de um passo: cancela o passo
    pass


class HardStop(Exception):               # Ctrl+C durante uma chamada ao robo
    pass


class RobotTimeout(Exception):
    def __init__(self, name, limit):
        Exception.__init__(self, "o robo nao respondeu ao comando %s em %.0f s" % (name, limit))


class TrajFailed(Exception):
    pass


# chamadas de garra: bloqueadas SEMPRE (regra fixa do teste)
FORBIDDEN_CALLS = ("open_gripper", "close_gripper", "grasp_with_tool", "release_with_tool")


def is_forbidden(name):
    return name in FORBIDDEN_CALLS or "gripper" in name.lower()


# ----------------------------------------------------------------------------
# Utilidades
# ----------------------------------------------------------------------------
def banner(txt):
    print("\n" + "=" * 74)
    print(txt)
    print("=" * 74)


def _json_default(o):
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.bool_,)):
        return bool(o)
    raise TypeError(type(o))


def jdump(obj):
    return json.dumps(obj, default=_json_default)


def r4(v):
    return [round(float(a), 4) for a in v]


def r2(v):
    return [round(float(a), 2) for a in v]


def print_table(headers, rows):
    widths = [max([len(str(h))] + [len(str(r[i])) for r in rows]) for i, h in enumerate(headers)]
    print("  ".join(str(h).rjust(w) for h, w in zip(headers, widths)))
    for r in rows:
        print("  ".join(str(c).rjust(w) for c, w in zip(r, widths)))


def parse_num(s):
    """Aceita virgula decimal."""
    return float(str(s).strip().replace(",", "."))


def to_m(p):
    """Pose [x,y,z mm, roll,pitch,yaw rad] -> PyNiryo (m, rad)."""
    return [p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0, float(p[3]), float(p[4]), float(p[5])]


def from_m(p):
    return [p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0, float(p[3]), float(p[4]), float(p[5])]


# ----------------------------------------------------------------------------
# Log: console gravado + CSV + resumo_run.txt, em draw_runs/<data_hora>/
# ----------------------------------------------------------------------------
class Tee:
    def __init__(self, stream, f):
        self._stream, self._f = stream, f

    def write(self, s):
        try:
            self._stream.write(s)
        except Exception:
            pass
        try:
            self._f.write(s)
            self._f.flush()
        except Exception:
            pass
        return len(s)

    def flush(self):
        try:
            self._stream.flush()
        except Exception:
            pass

    def __getattr__(self, name):
        return getattr(self._stream, name)


class CsvWriter:
    HEADER = ["timestamp", "fase", "tag", "alvo", "lido", "erro", "extra"]

    def __init__(self, path):
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(self.HEADER)

    def row(self, fase, tag, alvo=None, lido=None, erro=None, extra=None):
        def enc(v):
            if v is None:
                return ""
            if isinstance(v, (list, tuple, np.ndarray)):
                return jdump([round(float(a), 5) for a in v])
            return str(v)
        self.w.writerow([datetime.datetime.now().isoformat(timespec="milliseconds"), fase, tag,
                         enc(alvo), enc(lido), enc(erro), jdump(extra) if extra is not None else ""])
        self.f.flush()

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass


class RunLog:
    def __init__(self, base, sim):
        os.makedirs(base, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = os.path.join(base, stamp + ("_sim" if sim else ""))
        os.makedirs(self.dir, exist_ok=True)
        self.csv = CsvWriter(os.path.join(self.dir, "medicoes.csv"))

    def close(self):
        self.csv.close()


# ----------------------------------------------------------------------------
# Hardware status normalizado + avaliacao (mesma logica validada no calib_ned)
# ----------------------------------------------------------------------------
_NO_ERROR = (0, "0", "", None, False, "None", "none", "False", "[]")


def _is_err(v):
    if isinstance(v, (list, tuple)):
        return any(_is_err(a) for a in v)
    if isinstance(v, str):
        v = v.strip().strip("'\"").strip()        # o Ned devolve "''" quando nao ha mensagem
    return v not in _NO_ERROR


def evaluate_hw(cfg, hs):
    """Lista de (nivel, texto). ABORT, SOFT (aviso; o XL-320 da ferramenta e intermitente), CALIB, WARN."""
    out = []
    if not hs["connection_up"]:
        out.append(("ABORT", "connection_up = False"))
    if hs["calibration_in_progress"]:
        out.append(("ABORT", "calibracao em andamento"))
    if hs["calibration_needed"]:
        out.append(("CALIB", "calibration_needed = True"))
    t = hs["rpi_temp"]
    if t >= cfg.rpi_abort:
        out.append(("ABORT", "Raspberry %.1f C >= %.0f C" % (t, cfg.rpi_abort)))
    elif t >= cfg.rpi_warn:
        out.append(("WARN", "Raspberry %.1f C >= %.0f C" % (t, cfg.rpi_warn)))
    for i, t in enumerate(hs["motor_temps"]):
        name = hs["motor_names"][i] if i < len(hs["motor_names"]) else "motor%d" % (i + 1)
        if t >= cfg.motor_abort:
            out.append(("ABORT", "%s %.1f C >= %.0f C" % (name, t, cfg.motor_abort)))
        elif t >= cfg.motor_warn:
            out.append(("WARN", "%s %.1f C >= %.0f C" % (name, t, cfg.motor_warn)))
    if _is_err(hs["error_message"]):
        out.append(("SOFT", "error_message = %r" % (hs["error_message"],)))
    for i, e in enumerate(hs["hw_errors"]):
        if _is_err(e):
            name = hs["motor_names"][i] if i < len(hs["motor_names"]) else "motor%d" % (i + 1)
            out.append(("SOFT", "hardware_error %s = %r" % (name, e)))
    return out


def print_hw(hs):
    print("Raspberry: %.1f C | hardware_version: %s | connection_up: %s" %
          (hs["rpi_temp"], hs["hardware_version"], hs["connection_up"]))
    print("calibration_needed: %s | calibration_in_progress: %s | error_message: %r" %
          (hs["calibration_needed"], hs["calibration_in_progress"], hs["error_message"]))
    rows = []
    for i in range(len(hs["motor_names"])):
        rows.append((hs["motor_names"][i],
                     hs["motor_types"][i] if i < len(hs["motor_types"]) else "?",
                     "%.1f" % hs["motor_temps"][i] if i < len(hs["motor_temps"]) else "?",
                     "%.1f" % hs["motor_volts"][i] if i < len(hs["motor_volts"]) else "?",
                     repr(hs["hw_errors"][i]) if i < len(hs["hw_errors"]) else "?"))
    print_table(["motor", "tipo", "temp C", "tensao", "erro"], rows)


# ----------------------------------------------------------------------------
# RobotIO: unica camada que fala com a PyNiryo (ou com o robo falso). Aqui tudo e mm e rad.
# ----------------------------------------------------------------------------
class RobotIO:
    HANG_HINT = ("Verifique: (1) outro programa ainda conectado ao robo (PowerShell: Get-Process python; Niryo Studio); "
                 "(2) ping -t do cabo; (3) o robo travou e precisa reiniciar (desligue e ligue a fonte).")

    def __init__(self, cfg, connect_fn, sim=False):
        self.cfg = cfg
        self.connect_fn = connect_fn
        self.sim = sim
        self.r = connect_fn()
        self.moves = 0
        self.ik_ok = None
        self.hook = None
        self.plane = None                  # objeto Plane, definido no passo 3
        self.tcp_h = (cfg.tcp_u_mm, cfg.tcp_v_mm)
        self.speed_cur = None
        self.cur = None                    # ultima pose comandada (referencial do robo, mm/rad)
        self.blocked_calls = 0             # tentativas de chamada de garra barradas pelo script
        self.traj_used = collections.Counter()
        self.traj_disabled = {}
        self.traj_errors = []
        self.calls = collections.Counter()

    # --- toda chamada ao robo passa por aqui: thread com limite de tempo, garra proibida ---
    def _c(self, name, *args, limit=None):
        if is_forbidden(name):
            self.blocked_calls += 1
            raise SafetyError("chamada proibida ao robo: %s (a garra nao pode ser usada neste teste)" % name)
        self.calls[name] += 1
        fn = getattr(self.r, name)
        if self.sim:
            return fn(*args)
        if limit is None:
            limit = self.cfg.t_move_s if name.startswith("move") else self.cfg.t_read_s
        box = {}

        def work():
            try:
                box["v"] = fn(*args)
            except BaseException as e:           # repassado para a thread principal
                box["e"] = e

        th = threading.Thread(target=work, daemon=True)
        th.start()
        t0 = time.monotonic()
        try:
            while th.is_alive():
                th.join(0.2)
                if th.is_alive() and time.monotonic() - t0 > limit:
                    raise RobotTimeout(name, limit)
        except KeyboardInterrupt:
            raise HardStop()
        if "e" in box:
            raise box["e"]
        return box.get("v")

    # --- tempo (no --sim o relogio e virtual) ---
    def now(self):
        return self.r.clock() if self.sim else time.monotonic()

    def sleep(self, s):
        if s <= 0:
            return
        if self.sim:
            self.r.advance(s)
        else:
            time.sleep(s)

    def checkpoint(self):
        if msvcrt is not None:
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("p", "P", "\x1b"):
                    raise PanicStop()

    # --- leituras ---
    def pose_mm(self, wait=0.0):
        self.sleep(wait)
        return from_m(self._c("get_pose").to_list())

    def joints(self, wait=0.0):
        self.sleep(wait)
        return [float(a) for a in self._c("get_joints")]

    def hw_status(self):
        h = self._c("get_hardware_status")
        return dict(
            rpi_temp=float(h.rpi_temperature), hardware_version=h.hardware_version,
            connection_up=bool(h.connection_up), error_message=h.error_message,
            calibration_needed=bool(h.calibration_needed),
            calibration_in_progress=bool(h.calibration_in_progress),
            motor_names=list(h.motor_names), motor_types=list(h.motor_types),
            motor_temps=[float(a) for a in h.motors_temperature],
            motor_volts=[float(a) for a in h.motors_voltage], hw_errors=list(h.hardware_errors))

    def calibrate_auto(self):
        self._c("calibrate_auto", limit=self.cfg.t_calib_s)

    def probe_ik(self):
        try:
            q = self.joints()
            p = self._c("get_pose").to_list()
            qi = [float(a) for a in self._c("inverse_kinematics", [float(a) for a in p])]
            self.ik_ok = True
            return True, max(abs(a - b) for a, b in zip(q, qi))
        except Exception as e:
            self.ik_ok = False
            return False, str(e)

    def ik(self, p_mm):
        return [float(a) for a in self._c("inverse_kinematics", to_m(p_mm))]

    # --- limites ---
    def z_limit(self, x, y):
        c = self.cfg
        if self.plane is None:
            return c.z_floor_mm
        return max(c.z_floor_mm, self.plane.z(x, y) - c.max_below_mm)

    def joint_ok(self, q, ref_q=None):
        for j in range(6):
            lo, hi = self.cfg.joint_limits[j]
            if lo - self.cfg.joint_tol <= q[j] <= hi + self.cfg.joint_tol:
                continue
            if ref_q is not None:          # ja estava fora e nao piora (so a primeira subida, saindo do repouso)
                exc = max(lo - q[j], q[j] - hi)
                exc_ref = max(lo - ref_q[j], ref_q[j] - hi, 0.0)
                if exc <= exc_ref + 0.01:
                    continue
            raise SafetyError("alvo J%d = %.4f fora do limite [%.2f, %.2f]" % (j + 1, q[j], lo, hi))

    def check_xyz(self, p, free_xy=False):
        c = self.cfg
        x, y, z = p[0], p[1], p[2]
        m = c.box_margin_mm + math.hypot(*self.tcp_h)
        if not free_xy and not (c.area_x[0] - m <= x <= c.area_x[1] + m and c.area_y[0] - m <= y <= c.area_y[1] + m):
            raise SafetyError("alvo (%.1f, %.1f) fora da area x%s y%s (+%.0f mm)" % (x, y, c.area_x, c.area_y, m))
        zl = self.z_limit(x, y)
        if z < zl - 1e-6:
            raise SafetyError("z %.2f abaixo do minimo %.2f nesse ponto (plano - %.1f)" % (z, zl, c.max_below_mm))
        if z > c.z_ceiling_mm + 1e-6 and not free_xy:
            raise SafetyError("z %.1f acima do teto %.0f" % (z, c.z_ceiling_mm))

    def check_ik(self, p, ref_q=None):
        if not self.ik_ok:
            return
        try:
            q = self.ik(p)
        except Exception as e:
            raise SafetyError("IK nao resolveu o alvo %s (%s)" % (r2(p[:3]), e))
        self.joint_ok(q, ref_q)

    def check_path(self, plist):
        """Checa x, y, z de todos os pontos e a IK em alguns (a cada traj_ik_every e no ultimo)."""
        n = len(plist)
        for i, p in enumerate(plist):
            self.check_xyz(p)
        if self.ik_ok:
            for i in sorted(set(list(range(0, n, self.cfg.traj_ik_every)) + [n - 1])):
                self.check_ik(plist[i])

    # --- movimento ---
    def set_speed(self, pct):
        pct = int(pct)
        if pct != self.speed_cur:
            self._c("set_arm_max_velocity", pct)
            self.speed_cur = pct

    def _pre_move(self):
        self.checkpoint()
        if self.hook is not None and self.moves > 0 and self.moves % self.cfg.hw_check_every_moves == 0:
            self.hook()

    def move_linear(self, p, free_xy=False, ref_q=None, fallback_joint=False):
        p = [float(a) for a in p]
        self.check_xyz(p, free_xy)
        self.check_ik(p, ref_q)
        self._pre_move()
        try:
            self._c("move_linear_pose", to_m(p))
        except (RobotTimeout, HardStop):
            raise
        except Exception as e:
            if not fallback_joint:
                raise
            print("  aviso: movimento linear falhou (%s: %s); tentando move_pose (juntas)" % (type(e).__name__, e))
            self._c("move_pose", to_m(p))
        self.moves += 1
        self.cur = p

    def trajectory_available(self):
        return any(fn not in self.traj_disabled for fn in self.cfg.traj_order)

    def trajectory(self, plist):
        """Executa a lista de poses como trajetoria continua. Devolve o nome da funcao usada."""
        pts = [to_m(p) for p in plist]
        for fn in self.cfg.traj_order:
            if fn in self.traj_disabled:
                continue
            self._pre_move()
            try:
                if fn == "poses":
                    self._c("execute_trajectory_from_poses", [list(a) for a in pts], 0.0, limit=self.cfg.t_traj_s)
                else:
                    self._c("execute_trajectory_from_poses_and_joints", [list(a) for a in pts], ["pose"], 0.0,
                            limit=self.cfg.t_traj_s)
            except (SafetyError, RobotTimeout, HardStop, PanicStop):
                raise
            except Exception as e:
                msg = "%s: %s" % (type(e).__name__, e)
                self.traj_disabled[fn] = msg
                self.traj_errors.append((fn, msg))
                print("  AVISO: execute_trajectory_%s falhou (%s). Funcao desativada nesta sessao; "
                      "vou refazer o inicio do traco com o proximo metodo." % (fn, msg))
                raise TrajFailed(msg)
            self.moves += 1 + len(pts) // 50
            self.traj_used[fn] += 1
            self.cur = list(plist[-1])
            return fn
        raise TrajFailed("nenhuma funcao de trajetoria disponivel")

    # --- subir / parar ---
    def rise_z(self, p):
        """z para o qual subir a partir da pose p (nunca desce)."""
        c = self.cfg
        if self.plane is not None:
            return max(p[2], self.plane.z(p[0], p[1]) + c.travel_clear_mm)
        return p[2] + 20.0

    def rise_safe(self):
        """Parada limpa (tecla p): conexao ok; sobe na vertical a partir da pose lida."""
        if self.moves == 0:
            return                          # nada foi comandado ainda: nao ha o que desfazer
        try:
            p = self.pose_mm()
            z = self.rise_z(p)
            if z > p[2] + 0.5:
                self.set_speed(self.cfg.speed_contact)
                self.move_linear([p[0], p[1], z, p[3], p[4], p[5]], free_xy=True)
                print("Subiu para z = %.1f mm" % z)
        except Exception as e:
            print("Nao consegui subir sozinho (%s). Mova o braco manualmente." % e)

    def panic(self):
        """Ctrl+C no meio de um movimento: encerra a conexao, reconecta e sobe."""
        print("\n*** PARADA: encerrando a conexao e tentando subir ***")
        print("(a PyNiryo 1.0.5 nao tem funcao de stop: o movimento em curso termina antes)")
        try:
            self.r.close_connection()
        except Exception:
            pass
        try:
            self.r = self.connect_fn()
            self.speed_cur = None
            self.rise_safe()
        except Exception as e:
            print("Nao consegui reconectar para subir (%s). Mova o braco manualmente." % e)

    def close(self):
        try:
            self.r.close_connection()
        except Exception:
            pass


def check_socket(ip, port, tries, wait, tout=2.0):
    """Testa o socket 40001 antes de abrir a PyNiryo. Devolve (ok, ultimo_erro)."""
    err = None
    for i in range(tries):
        try:
            s = socket.create_connection((ip, port), timeout=tout)
            s.close()
            return True, None
        except OSError as e:
            err = e
            print("  tentativa %d/%d: sem resposta em %s:%d (%s)" % (i + 1, tries, ip, port, e))
            if i < tries - 1:
                time.sleep(wait)
    return False, err


# ----------------------------------------------------------------------------
# Plano da superficie
# ----------------------------------------------------------------------------
class Plane:
    X0 = 240.0

    def __init__(self, a, b, c, mode, tilt_deg, resid):
        self.a, self.b, self.c, self.mode = a, b, c, mode
        self.tilt_deg, self.resid = tilt_deg, resid

    def z(self, x, y):
        return self.c + self.a * (x - self.X0) + self.b * y

    def as_dict(self):
        return dict(mode=self.mode, a=self.a, b=self.b, c=self.c, tilt_deg=self.tilt_deg, resid=list(self.resid))


def fit_plane(pts, mode="inclinado"):
    """pts: lista de (x, y, z). Minimos quadrados z = c + a (x-240) + b y. 'horizontal' = media das alturas."""
    P = np.array(pts, dtype=float)
    if mode == "horizontal":
        c = float(P[:, 2].mean())
        res = P[:, 2] - c
        return Plane(0.0, 0.0, c, mode, 0.0, res)
    A = np.column_stack([P[:, 0] - Plane.X0, P[:, 1], np.ones(len(P))])
    sol, *_ = np.linalg.lstsq(A, P[:, 2], rcond=None)
    a, b, c = (float(v) for v in sol)
    res = P[:, 2] - A @ sol
    return Plane(a, b, c, mode, math.degrees(math.atan(math.hypot(a, b))), res)


# ----------------------------------------------------------------------------
# Contexto
# ----------------------------------------------------------------------------
class Ctx:
    def __init__(self, cfg, io, log, args, operator=None):
        self.cfg, self.io, self.log, self.args, self.operator = cfg, io, log, args, operator
        self.t_start = time.time()
        self.console_path = None
        self.hw0 = None
        self.issues0 = []
        self.warnings = []
        self.latency = None
        self.tool_note = ""
        self.z_init = None
        self.init_pose = None
        self.area = (cfg.area_x, cfg.area_y)
        self.touches = []            # dict(idx, name, x, y, cmd_z, z, pose)
        self.plane_choice = None
        self.tcp = None              # dict(...) resultado do modulo TCP
        self.figures = []            # dict(...) uma por figura desenhada
        self.regs = []               # vertices registrados
        self.measure = []            # medidas digitadas
        self.last_fig = None
        self.phases = {}
        self.accepted_soft = set()
        self.ended = False
        io.hook = lambda: self.safety_check(light=True)

    def warn(self, txt):
        if txt not in self.warnings:
            self.warnings.append(txt)
        print("  AVISO: " + txt)

    def ask(self, kind, prompt):
        """Todo prompt passa aqui. No --sim o operador automatico responde."""
        if self.operator is not None:
            r = self.operator.answer(kind, prompt, self)
            print("%s%s   [operador simulado]" % (prompt, r))
            return str(r).strip()
        try:
            return input(prompt).strip()
        except EOFError:
            raise QuitRun()

    def ask_float(self, kind, prompt, lo, hi, default=None):
        for _ in range(25):
            r = self.ask(kind, prompt)
            if r == "" and default is not None:
                return float(default)
            try:
                v = parse_num(r)
            except ValueError:
                print("  valor invalido; digite so o numero em mm.")
                continue
            if not (lo <= v <= hi):
                print("  fora do intervalo [%g, %g]." % (lo, hi))
                continue
            return v
        raise QuitRun()

    def safety_check(self, light=False):
        hs = self.io.hw_status()
        issues = evaluate_hw(self.cfg, hs)
        for lvl, txt in issues:
            if lvl == "ABORT" or (not light and lvl in ("WARN", "SOFT")):
                print("  [%s] %s" % (lvl, txt))
            if lvl in ("WARN", "SOFT") and txt not in self.warnings:
                self.warnings.append("%s: %s" % (lvl, txt))
        ab = [t for l, t in issues if l == "ABORT"]
        if ab:
            raise SafetyError("hardware: " + "; ".join(ab))
        return hs


# ----------------------------------------------------------------------------
# Orientacao e poses de referencia (com TCP horizontal)
# ----------------------------------------------------------------------------
def yaw_at(cfg, x, y):
    if cfg.yaw_mode == "fixed":
        return cfg.yaw_fixed
    return math.atan2(y, x) + cfg.yaw_offset


def mkpose(ctx, x, y, z, yaw=None):
    """Pose do ponto de referencia do robo para a PONTA da caneta ficar em (x, y, z).
    Ponta = referencia + Rz(yaw) * (u, v). z da referencia = z da ponta (offset vertical absorvido pelo toque)."""
    if yaw is None:
        yaw = yaw_at(ctx.cfg, x, y)
    u, v = ctx.io.tcp_h
    c, s = math.cos(yaw), math.sin(yaw)
    return [x - (c * u - s * v), y - (s * u + c * v), z, ctx.cfg.roll, ctx.cfg.pitch, yaw]


# ----------------------------------------------------------------------------
# Robo falso (--sim). SO PARA TESTAR A LOGICA: a geometria e aproximada, NAO e a do Ned.
# Tem verdade-terreno escondida (plano inclinado, offset da ponta, marca do TCP) para validar os calculos,
# registra a tinta (onde a ponta encostou no papel) e CONTA qualquer chamada de garra.
# ----------------------------------------------------------------------------
class SimKin:
    D1, L2, L3, L4 = 0.17, 0.221, 0.28, 0.12

    @classmethod
    def fk(cls, q):
        a1 = q[1]
        a2 = a1 + math.pi / 2 + q[2]
        a3 = a2 + q[4]
        r = cls.L2 * math.sin(a1) + cls.L3 * math.sin(a2) + cls.L4 * math.sin(a3)
        z = cls.D1 + cls.L2 * math.cos(a1) + cls.L3 * math.cos(a2) + cls.L4 * math.cos(a3)
        return [r * math.cos(q[0]), r * math.sin(q[0]), z, q[3], a3 - math.pi / 2, q[0] + q[5]]

    @classmethod
    def ik(cls, p):
        x, y, z, roll, pitch, yaw = p
        q1 = math.atan2(y, x)
        r = math.hypot(x, y)
        a3 = pitch + math.pi / 2
        rw = r - cls.L4 * math.sin(a3)
        zw = z - cls.L4 * math.cos(a3) - cls.D1
        d = math.hypot(rw, zw)
        if d > cls.L2 + cls.L3 - 1e-6 or d < abs(cls.L2 - cls.L3) + 1e-6:
            raise ValueError("pose fora do alcance")
        alpha = math.atan2(rw, zw)
        beta = math.acos((cls.L2 ** 2 + d ** 2 - cls.L3 ** 2) / (2 * cls.L2 * d))
        a1 = alpha - beta
        a2 = math.atan2(rw - cls.L2 * math.sin(a1), zw - cls.L2 * math.cos(a1))
        return [q1, a1, a2 - a1 - math.pi / 2, roll, a3 - a2, yaw - q1]


class _PoseObj:
    def __init__(self, v):
        self.v = list(v)

    def to_list(self):
        return list(self.v)


class _SimHW:
    pass


class SimNed:
    OVER = np.array([0.0, 0.0, 0.0, 0.0008, 0.0006, 0.0005])     # erro por sentido (pequeno: so para dar vida)
    NOISE = np.array([0.0001, 0.0001, 0.0001, 0.0004, 0.0004, 0.0004])
    TAU, KAPPA = 0.12, 0.015
    # verdade escondida
    PLANE = (70.0, 0.0040, -0.0030)        # z(240, 0) = 70 mm; inclinacoes em mm/mm (cerca de 0.29 graus)
    TIP_OFFSET = (2.0, -1.5)               # (u, v) mm no referencial do yaw
    MARK = (243.0, 4.0)                    # marca no papel usada no modulo TCP (mm, base)

    def __init__(self, seed=1, fault=None, gripper_trap=False):
        self.rng = np.random.default_rng(seed)
        self.fault = fault
        self.t = 0.0
        start = [0.150, 0.020, 0.110, 0.0, 1.20, 0.30]      # repouso falso baixo: testa a subida inicial
        q0 = np.array(SimKin.ik(start))
        self.cmd, self.final, self.gap = q0.copy(), q0.copy(), np.zeros(6)
        self.t_end = 0.0
        self.sign = np.ones(6)
        self.speed = 100
        self.calibrated = fault != "calib"
        self.cal_until = None
        self.gripper_calls = 0
        self.n_moves = 0
        self.n_traj = 0
        self.traj_points = 0
        self.ink = []                      # (x, y) da ponta em contato (mm)
        self.ink_tag = ""
        self.collisions = []
        self.min_depth = 0.0
        self.max_speed_contact = 0
        self.fail_traj = {"poses": 0, "poses_and_joints": 0}      # injecao: quantas chamadas devem falhar

    # --- verdade-terreno ---
    def plane_z(self, x, y):
        return self.PLANE[0] + self.PLANE[1] * (x - 240.0) + self.PLANE[2] * y

    def true_pose(self):
        return SimKin.fk(list(self._actual_now()))

    def tip_of(self, pose_m):
        x, y, z, _, _, yaw = pose_m
        u, v = self.TIP_OFFSET
        c, s = math.cos(yaw), math.sin(yaw)
        return (x * 1000 + c * u - s * v, y * 1000 + s * u + c * v, z * 1000)

    def _tip_event(self, pose_m, contact_ok=True):
        tx, ty, tz = self.tip_of(pose_m)
        d = tz - self.plane_z(tx, ty)
        self.min_depth = min(self.min_depth, d)
        if d < -3.0:
            self.collisions.append((round(tx, 1), round(ty, 1), round(d, 2)))
        if d <= 0.05:
            self.ink.append((tx, ty, self.ink_tag))

    # relogio virtual
    def clock(self):
        return self.t

    def advance(self, s):
        self.t += s

    def _lat(self):
        self.t += float(self.rng.uniform(0.015, 0.035))

    def _actual_now(self):
        return self.final + self.gap * math.exp(-(self.t - self.t_end) / self.TAU)

    def _move(self, qcmd, extra_time=0.0):
        if self.cal_until is not None and self.t < self.cal_until:
            raise RuntimeError("calibracao em andamento")
        if not self.calibrated:
            raise RuntimeError("robo nao calibrado")
        qcmd = np.array(qcmd, dtype=float)
        d = qcmd - self.cmd
        s = np.where(np.abs(d) > 1e-9, np.sign(d), self.sign)
        self.sign = s
        err = s * self.OVER + self.rng.normal(0.0, 1.0, 6) * self.NOISE
        self.final = qcmd + err
        self.gap = -d * self.KAPPA
        dur = float(np.max(np.abs(d))) / (1.2 * self.speed / 100.0) + 0.2 + extra_time
        self.t += dur
        self.t_end = self.t
        self.cmd = qcmd
        self.n_moves += 1

    # --- API espelhando NiryoRobot ---
    def set_arm_max_velocity(self, pct):
        self.speed = max(1, min(100, int(pct)))

    def _goto_pose(self, p):
        if len(p) != 6:
            raise RuntimeError("pose invalida")
        q = SimKin.ik([float(a) for a in p])
        self._move(q)
        self._tip_event(SimKin.fk(list(self.final)))

    def move_pose(self, p):
        self._goto_pose(p)

    def move_linear_pose(self, p):
        self._goto_pose(p)

    def _traj(self, poses, name):
        if self.fail_traj.get(name, 0) > 0:
            self.fail_traj[name] -= 1
            raise RuntimeError("trajetoria rejeitada (injetado)")
        if len(poses) < 1:
            raise RuntimeError("trajetoria vazia")
        qs = [SimKin.ik([float(a) for a in p]) for p in poses]
        length = 0.0
        prev = SimKin.fk(list(self.final))
        for p in poses:
            length += math.dist(prev[:3], p[:3])
            prev = p
        for q in qs[:-1]:
            fkq = SimKin.fk(q)
            noisy = [fkq[0] + self.rng.normal(0, 5e-5), fkq[1] + self.rng.normal(0, 5e-5)] + fkq[2:]
            self._tip_event(noisy)
        self._move(qs[-1], extra_time=length / (0.06 * self.speed / 100.0))
        self._tip_event(SimKin.fk(list(self.final)))
        self.n_traj += 1
        self.traj_points += len(poses)

    def execute_trajectory_from_poses(self, poses, dist_smoothing=0.0):
        self._traj(poses, "poses")

    def execute_trajectory_from_poses_and_joints(self, poses, list_type=None, dist_smoothing=0.0):
        self._traj(poses, "poses_and_joints")

    def get_joints(self):
        self._lat()
        return list(self._actual_now() + self.rng.normal(0.0, 5e-5, 6))

    def get_pose(self):
        self._lat()
        return _PoseObj(SimKin.fk(list(self._actual_now() + self.rng.normal(0.0, 5e-5, 6))))

    def inverse_kinematics(self, p):
        try:
            return SimKin.ik([float(a) for a in p])
        except ValueError as e:
            raise RuntimeError(str(e))

    def need_calibration(self):
        return not self.calibrated

    def calibrate_auto(self):
        if not self.calibrated:
            self.cal_until = self.t + 6.0
            self.t += 6.0

    def get_hardware_status(self):
        self._lat()
        if self.cal_until is not None and self.t >= self.cal_until:
            self.calibrated, self.cal_until = True, None
        h = _SimHW()
        warm = 3.0 * (1 - math.exp(-self.t / 900.0))
        h.rpi_temperature = 48.0 + warm
        h.hardware_version = "ned1"
        h.connection_up = True
        h.error_message = "''"
        h.calibration_needed = not self.calibrated
        h.calibration_in_progress = self.cal_until is not None and self.t < self.cal_until
        h.motor_names = ["Stepper 1", "Stepper 2", "Stepper 3", "XL-430 4", "XL-430 5", "XL-320 6", "Tool"]
        h.motor_types = ["Niryo Stepper"] * 3 + ["XL-430", "XL-430", "XL-320", "XL-320"]
        h.motors_temperature = [34.0 + warm + 0.001 * self.n_moves * (j + 1) / 6 for j in range(7)]
        h.motors_voltage = [12.0] * 7
        h.hardware_errors = [0, 0, 0, 0, 0, 0, 1]          # Tool intermitente: so aviso
        if self.fault == "temp":
            h.motors_temperature[2] = 70.0
        return h

    def close_connection(self):
        pass

    # --- garra: NUNCA deve ser chamada; se for, conta e levanta erro ---
    def _grip(self, *a, **k):
        self.gripper_calls += 1
        raise AssertionError("chamada de garra no robo falso")

    open_gripper = close_gripper = grasp_with_tool = release_with_tool = _grip


# ----------------------------------------------------------------------------
# Operador simulado: no --sim responde aos prompts como um humano treinado
# ----------------------------------------------------------------------------
class SimOperator:
    SCRIPT = [
        ("q", ["40", ""]),                    # quadrado 40 mm no centro
        ("r", ["50", "30", ""]),              # retangulo 50 x 30
        ("t", ["40", ""]),                    # triangulo lado 40
        ("c", ["20", ""]),                    # circulo raio 20
        ("z", ["60", ""]),                    # zigue-zague com corte, incisao 60
        ("s", ["40", ""]),                    # sem corte, incisao 40
        ("m", ["", "80.3", "79.6", "0.4 -0.2"]),   # padrao de medicao
        ("", ["80.1", "79.9", ""]),          # Enter repete a ultima figura (o padrao de medicao) e mede de novo
        ("q", ["200", "100", "300 0", "240 0"]),   # valor invalido, depois nao cabe em (300,0), depois cabe
        ("u", ["1.0"]),                       # pressao 1.0 mm
        ("v", []),                            # desliga registro de vertices
        ("y", []),                            # yaw fixo
        ("c", ["10", ""]),                    # circulo com yaw fixo, sem registro
        ("y", []),
        ("v", []),
        ("a", ["2"]),                         # refaz o ponto 2 da altura
        ("k", []),                            # refaz o TCP
        ("q", ["30", ""]),                    # quadrado depois do TCP
        ("i", []),
        ("f", []),
    ]

    def __init__(self, seed=5):
        self.menu = list(self.SCRIPT)
        self.queue = []
        self.tcp_phase = 0

    def sim(self, ctx):
        return ctx.io.r

    def answer(self, kind, prompt, ctx):
        s = self.sim(ctx)
        if kind == "menu":
            if not self.menu:
                return "f"
            key, ans = self.menu.pop(0)
            self.queue = list(ans)
            return key
        if kind in ("param", "center", "measure", "which"):
            return self.queue.pop(0) if self.queue else ""
        if kind == "touch":
            p = s.true_pose()
            tx, ty, tz = s.tip_of([p[0], p[1], p[2], 0, 0, p[5]])
            d = tz - s.plane_z(tx, ty)
            if d > 12:
                return "1"
            if d > 1.3:
                return "2"
            if d > 0.12:
                return "3"
            if d < -0.12:
                return "6"
            return "ok"
        if kind == "tcp_jog":
            p = s.true_pose()
            tx, ty, tz = s.tip_of([p[0], p[1], p[2], 0, 0, p[5]])
            dx, dy = s.MARK[0] - tx, s.MARK[1] - ty
            if abs(dx) > 0.2:
                return "x%+.1f" % dx
            if abs(dy) > 0.2:
                return "y%+.1f" % dy
            return "ok"
        return ""            # confirmacoes (Enter), altura inicial padrao, plano inclinado padrao, area padrao


# ----------------------------------------------------------------------------
# Geometria das figuras (tudo em mm, coordenadas da PONTA na base). Cada figura vira um "plano":
#   strokes: lista de tracos {label, segs, depth, reg, clear}; segs = lista de segmentos densos (ponto a cada 1 mm)
#   touches: lista de toques curtos [(x, y, label)] (zigue-zague)
# Cada traco comeca no ponto de menor x+y (ou o ponto do zigue-zague pedido) para chegar por +x/+y.
# ----------------------------------------------------------------------------
def seg_dense(a, b, step):
    n = max(1, int(math.ceil(math.dist(a, b) / step - 1e-9)))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def poly_segs(vertices, step):
    return [seg_dense(vertices[i], vertices[i + 1], step) for i in range(len(vertices) - 1)]


def merge_segs(segs):
    out = list(segs[0])
    for s in segs[1:]:
        out.extend(s[1:])
    return out


def _stroke(label, segs, depth, reg=True, clear=None):
    return dict(label=label, segs=segs, depth=depth, reg=reg, clear=clear)


def plan_square(cfg, c, p):
    s = p[0]
    h = s / 2.0
    v = [(c[0] - h, c[1] - h), (c[0] + h, c[1] - h), (c[0] + h, c[1] + h), (c[0] - h, c[1] + h), (c[0] - h, c[1] - h)]
    return dict(strokes=[_stroke("quadrado", poly_segs(v, cfg.traj_step_mm), cfg.press_mm)], touches=[])


def plan_rect(cfg, c, p):
    w, hh = p[0] / 2.0, p[1] / 2.0
    v = [(c[0] - w, c[1] - hh), (c[0] + w, c[1] - hh), (c[0] + w, c[1] + hh), (c[0] - w, c[1] + hh), (c[0] - w, c[1] - hh)]
    return dict(strokes=[_stroke("retangulo", poly_segs(v, cfg.traj_step_mm), cfg.press_mm)], touches=[])


def plan_triangle(cfg, c, p):
    s = p[0]
    h = s * math.sqrt(3.0) / 2.0
    v1 = (c[0] - h / 3.0, c[1] - s / 2.0)         # menor x+y
    v2 = (c[0] - h / 3.0, c[1] + s / 2.0)
    v3 = (c[0] + 2.0 * h / 3.0, c[1])
    return dict(strokes=[_stroke("triangulo", poly_segs([v1, v3, v2, v1], cfg.traj_step_mm), cfg.press_mm)], touches=[])


def plan_circle(cfg, c, p):
    r = p[0]
    a0 = math.radians(225.0)                       # ponto de menor x+y
    segs = []
    for k in range(4):
        n = max(2, int(math.ceil((math.pi / 2 * r) / cfg.traj_step_mm - 1e-9)))
        segs.append([(c[0] + r * math.cos(a0 + (k + i / n) * math.pi / 2), c[1] + r * math.sin(a0 + (k + i / n) * math.pi / 2))
                     for i in range(n + 1)])
    return dict(strokes=[_stroke("circulo", segs, cfg.press_mm)], touches=[])


def zig_points(cfg, c, L):
    """Pontos de sutura como o LinearPatternGenerator: margin, spacing, entrada +entry_offset, saida -entry_offset."""
    y0 = c[1] - L / 2.0
    usable = L - 2.0 * cfg.zig_margin
    if usable < 0:
        return []
    n = int(usable // cfg.zig_spacing) + 1
    pts = []
    for i in range(n):
        y = y0 + cfg.zig_margin + i * cfg.zig_spacing
        pts.append(((c[0] + cfg.zig_entry_offset, y), (c[0] - cfg.zig_entry_offset, y)))
    return pts


def plan_zigzag(cfg, c, p, cut):
    L = p[0]
    pts = zig_points(cfg, c, L)
    strokes, touches = [], []
    d_zig = cfg.press_mm + cfg.zig_extra_mm
    if cut:
        strokes.append(_stroke("incisao", [seg_dense((c[0], c[1] - L / 2.0), (c[0], c[1] + L / 2.0), cfg.traj_step_mm)],
                               cfg.press_mm))
    seq = []
    for e, x in pts:
        seq += [e, x]
    if len(seq) >= 2:
        segs = [seg_dense(seq[i], seq[i + 1], cfg.traj_step_mm) for i in range(len(seq) - 1)]
        strokes.append(_stroke("zigzag", [merge_segs(segs)], d_zig, reg=False))
    for i, (e, x) in enumerate(pts):
        touches.append((e[0], e[1], "entrada %d" % (i + 1), d_zig))
        touches.append((x[0], x[1], "saida %d" % (i + 1), d_zig))
    return dict(strokes=strokes, touches=touches, n_stitches=len(pts))


def plan_measure(cfg, c, p):
    n, sp, cr = cfg.meas_n, cfg.meas_spacing_mm, cfg.meas_cross_mm / 2.0
    off = (n - 1) / 2.0
    strokes = []
    for iy in range(n):
        order = range(n) if iy % 2 == 0 else range(n - 1, -1, -1)
        for ix in order:
            x = c[0] + (ix - off) * sp
            y = c[1] + (iy - off) * sp
            strokes.append(_stroke("cruz(%d,%d) y" % (ix + 1, iy + 1),
                                   [seg_dense((x, y - cr), (x, y + cr), cfg.traj_step_mm)], cfg.press_mm, reg=False))
            strokes.append(_stroke("cruz(%d,%d) x" % (ix + 1, iy + 1),
                                   [seg_dense((x - cr, y), (x + cr, y), cfg.traj_step_mm)], cfg.press_mm, reg=False))
    return dict(strokes=strokes, touches=[])


def plan_points(plan):
    pts = []
    for st in plan["strokes"]:
        for sg in st["segs"]:
            pts.extend(sg)
    pts.extend((t[0], t[1]) for t in plan["touches"])
    return pts


def plan_fits(plan, area):
    (x0, x1), (y0, y1) = area
    e = 1e-6
    return all(x0 - e <= x <= x1 + e and y0 - e <= y <= y1 + e for x, y in plan_points(plan))


# registro das figuras: chave do menu -> (nome, [(prompt, lo, hi, default)], construtor)
def figure_table(cfg):
    sr, cr = cfg.side_range, cfg.circle_r_range
    return {
        "q": ("Quadrado", [("lado (mm)", sr[0], sr[1], None)], lambda c, p: plan_square(cfg, c, p)),
        "r": ("Retangulo", [("largura (mm)", sr[0], sr[1], None), ("altura (mm)", sr[0], sr[1], None)],
              lambda c, p: plan_rect(cfg, c, p)),
        "t": ("Triangulo equilatero", [("lado (mm)", sr[0], sr[1], None)], lambda c, p: plan_triangle(cfg, c, p)),
        "c": ("Circulo", [("raio (mm)", cr[0], cr[1], None)], lambda c, p: plan_circle(cfg, c, p)),
        "z": ("Zigue-zague COM corte",
              [("comprimento da incisao (mm)", cfg.incision_min, cfg.incision_max, cfg.incision_default)],
              lambda c, p: plan_zigzag(cfg, c, p, True)),
        "s": ("Zigue-zague SEM corte",
              [("comprimento da linha de pontos (mm)", cfg.incision_min, cfg.incision_max, cfg.incision_default)],
              lambda c, p: plan_zigzag(cfg, c, p, False)),
        "m": ("Padrao de medicao (grade %dx%d de cruzes)" % (cfg.meas_n, cfg.meas_n), [],
              lambda c, p: plan_measure(cfg, c, p)),
    }


def max_fit(spec, params, center, area):
    """Maior tamanho (mesma proporcao dos parametros pedidos) que cabe na area nesse centro.
    Devolve a lista de parametros, ou None se nem o tamanho minimo cabe."""
    name, plist, build = spec
    if not plist:
        return None
    los = [p[1] for p in plist]
    his = [p[2] for p in plist]

    def at(k):
        return [min(max(los[i], params[i] * k), his[i]) for i in range(len(params))]

    if not plan_fits(build(center, los), area):
        return None
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = (lo + hi) / 2.0
        if plan_fits(build(center, at(mid)), area):
            lo = mid
        else:
            hi = mid
    return [math.floor(v * 10.0) / 10.0 for v in at(lo)]


# ----------------------------------------------------------------------------
# Movimentos de alto nivel (tudo no plano calibrado)
# ----------------------------------------------------------------------------
def go(ctx, x, y, z, speed, yaw=None, free_xy=False, fallback_joint=False, ref_q=None):
    ctx.io.set_speed(speed)
    ctx.io.move_linear(mkpose(ctx, x, y, z, yaw), free_xy=free_xy, fallback_joint=fallback_joint, ref_q=ref_q)


def vertical_to(ctx, z, speed=None):
    io = ctx.io
    p = list(io.cur)
    p[2] = z
    io.set_speed(ctx.cfg.speed_contact if speed is None else speed)
    io.move_linear(p)


def approach(ctx, x0, y0, depth, clear):
    """Chega ao inicio de um traco por +x/+y: sobe na vertical, desloca no ar (plano + clear), desce ao pre-ponto
    (x0 - 5, y0 - 5, plano + 5) e entra na diagonal ate o ponto de contato."""
    cfg, io = ctx.cfg, ctx.io
    pl = io.plane
    cur = io.cur
    zt = pl.z(cur[0], cur[1]) + clear
    if cur[2] < zt - 0.05:
        vertical_to(ctx, zt)
    px, py = x0 - cfg.pre_dist_mm, y0 - cfg.pre_dist_mm
    go(ctx, px, py, pl.z(px, py) + clear, cfg.speed_air)
    go(ctx, px, py, pl.z(px, py) + cfg.pre_air_mm, cfg.speed_contact)
    go(ctx, x0, y0, pl.z(x0, y0) - depth, cfg.speed_contact)


def retract(ctx, clear):
    cur = ctx.io.cur
    vertical_to(ctx, ctx.io.plane.z(cur[0], cur[1]) + clear)


def register(ctx, fig, label):
    """Le a pose depois de 1.5 s e compara com a pose comandada (referencial do robo)."""
    io, cfg = ctx.io, ctx.cfg
    tgt = list(io.cur)
    p = io.pose_mm(wait=cfg.read_wait_s)
    err = [p[i] - tgt[i] for i in range(3)] + [p[i] - tgt[i] for i in range(3, 6)]
    rec = dict(fig=fig["tag"], label=label, target=tgt, read=p, err=err)
    ctx.regs.append(rec)
    fig["regs"].append(rec)
    ctx.log.csv.row("vertice", "%s | %s" % (fig["tag"], label), alvo=tgt, lido=p, erro=err, extra=dict(fig=fig["tag"]))
    print("   registrado %-26s dx %+6.2f  dy %+6.2f  dz %+6.2f mm" % (label, err[0], err[1], err[2]))
    return rec


def run_polyline(ctx, pts, depth, fig, label):
    """Executa os pontos (a partir do segundo) como trajetoria continua; fallback: move_linear_pose a cada 5 mm."""
    io, cfg = ctx.io, ctx.cfg
    pl = io.plane
    plist = [mkpose(ctx, x, y, pl.z(x, y) - depth) for x, y in pts[1:]]
    if not plist:
        return "nenhuma"
    io.check_path(plist)
    io.set_speed(cfg.speed_contact)
    t0 = io.now()
    for _ in range(4):
        if io.trajectory_available():
            try:
                fn = io.trajectory(plist)
                break
            except TrajFailed:
                io.cur = io.pose_mm(wait=0.3)               # estado desconhecido: le onde o robo esta
                approach(ctx, pts[0][0], pts[0][1], depth, cfg.travel_clear_mm)
                continue
        else:
            k = max(1, int(round(cfg.seg_fallback_mm / cfg.traj_step_mm)))
            idx = list(range(k - 1, len(plist), k))
            if not idx or idx[-1] != len(plist) - 1:
                idx.append(len(plist) - 1)
            for i in idx:
                io.move_linear(plist[i])
            fn = "move_linear_pose_%gmm" % cfg.seg_fallback_mm
            io.traj_used[fn] += 1
            break
    else:
        raise SafetyError("nao consegui executar a trajetoria de %s" % label)
    fig["traj"][fn] += 1
    fig["strokes_t"].append((label, len(plist), io.now() - t0, fn))
    return fn


def exec_stroke(ctx, fig, st):
    cfg = ctx.cfg
    clear = st["clear"] if st["clear"] is not None else cfg.travel_clear_mm
    segs = st["segs"]
    x0, y0 = segs[0][0]
    t0 = ctx.io.now()
    print(" traco '%s': %d pontos, profundidade %.2f mm abaixo do plano" %
          (st["label"], sum(len(s) for s in segs) - len(segs) + 1, st["depth"]))
    approach(ctx, x0, y0, st["depth"], clear)
    reg = st["reg"] and cfg.register_vertices
    if reg:
        register(ctx, fig, st["label"] + " inicio")
        for i, sg in enumerate(segs):
            run_polyline(ctx, sg, st["depth"], fig, "%s seg%d" % (st["label"], i + 1))
            register(ctx, fig, "%s v%d" % (st["label"], i + 1))
    else:
        run_polyline(ctx, merge_segs(segs), st["depth"], fig, st["label"])
    retract(ctx, clear)
    fig["t_strokes"].append((st["label"], ctx.io.now() - t0))


def exec_touch(ctx, fig, x, y, depth, label):
    approach(ctx, x, y, depth, ctx.cfg.touch_clear_mm)
    register(ctx, fig, label)
    retract(ctx, ctx.cfg.touch_clear_mm)


def run_figure(ctx, key, spec, params, center):
    cfg, io = ctx.cfg, ctx.io
    name, plist, build = spec
    plan = build(center, params)
    fig = dict(key=key, name=name, tag="%02d-%s" % (len(ctx.figures) + 1, key), params=list(params),
               center=list(center), regs=[], traj=collections.Counter(), strokes_t=[], t_strokes=[],
               press=cfg.press_mm, yaw_mode=cfg.yaw_mode, register=cfg.register_vertices,
               tcp=list(io.tcp_h), status="ok", t_wall=0.0, n_touches=len(plan["touches"]))
    banner("%s  params %s  centro (%.1f, %.1f)" % (name, params, center[0], center[1]))
    print("Parada: p ou Esc entre movimentos; Ctrl+C. IMEDIATA = BOTAO FISICO / FONTE.")
    t0 = io.now()
    ctx.figures.append(fig)
    ctx.last_fig = (key, spec, list(params), list(center))
    if hasattr(io.r, "ink_tag"):
        io.r.ink_tag = fig["tag"]
    try:
        for st in plan["strokes"]:
            exec_stroke(ctx, fig, st)
        for (x, y, label, depth) in plan["touches"]:
            exec_touch(ctx, fig, x, y, depth, label)
        retract(ctx, cfg.travel_clear_mm)
    except PanicStop:
        fig["status"] = "parada (tecla p)"
        print("\nPARADA pedida. Subindo.")
        io.rise_safe()
    except SafetyError as e:
        fig["status"] = "seguranca: %s" % e
        print("\nSEGURANCA: %s" % e)
        io.rise_safe()
    except (RobotTimeout, HardStop, QuitRun):
        fig["status"] = "interrompida"
        fig["t_wall"] = io.now() - t0
        raise
    except Exception as e:
        import traceback
        traceback.print_exc()
        fig["status"] = "erro: %s: %s" % (type(e).__name__, e)
        print("\nERRO na figura: %s: %s\nCopie esta mensagem completa para analise." % (type(e).__name__, e))
        io.rise_safe()
    fig["t_wall"] = io.now() - t0
    if fig["regs"]:
        e = np.array([r["err"][:3] for r in fig["regs"]])
        exy = np.hypot(e[:, 0], e[:, 1])
        print("\nFigura: %s | %.1f s | vertices registrados %d | erro xy medio %.2f mm, max %.2f mm" %
              (fig["status"], fig["t_wall"], len(e), exy.mean(), exy.max()))
    else:
        print("\nFigura: %s | %.1f s" % (fig["status"], fig["t_wall"]))
    write_run_summary(ctx, final=False)
    return fig


# ----------------------------------------------------------------------------
# Jog e passos do fluxo
# ----------------------------------------------------------------------------
JOG_Z = {"1": -10.0, "2": -1.0, "3": -0.1, "4": 10.0, "5": 1.0, "6": 0.1}
JOG_HELP_Z = ("  1 = desce 10 mm   2 = desce 1 mm   3 = desce 0,1 mm\n"
              "  4 = sobe 10 mm    5 = sobe 1 mm    6 = sobe 0,1 mm\n"
              "  numero com sinal (ex. -0.5 ou +3) = deslocamento em z, em mm")


def parse_jog(s, allow_xy=False):
    """Devolve ('d', eixo, mm) ou ('w', palavra)."""
    s = s.strip().lower().replace(",", ".")
    if s in JOG_Z:
        return ("d", "z", JOG_Z[s])
    if allow_xy and len(s) > 1 and s[0] in "xyz":
        try:
            return ("d", s[0], float(s[1:]))
        except ValueError:
            pass
    try:
        return ("d", "z", float(s))
    except ValueError:
        return ("w", s)


def touch_points(area):
    (x0, x1), (y0, y1) = area
    return [("centro", (x0 + x1) / 2.0, (y0 + y1) / 2.0), ("canto x-y-", x0, y0), ("canto x+y-", x1, y0),
            ("canto x+y+", x1, y1), ("canto x-y+", x0, y1)]


def step_start(ctx):
    cfg, io = ctx.cfg, ctx.io
    banner("1 - INICIO: pre-checagem e primeira subida")
    t0 = io.now()
    print("A caneta ja deve estar montada no suporte. A garra NAO sera aberta, fechada nem mudada de velocidade.")
    print("Papel plano preso na mesa, area livre ao redor e acima do braco, voce perto do botao fisico / fonte.")
    hs = io.hw_status()
    ctx.hw0 = hs
    print_hw(hs)
    issues = evaluate_hw(cfg, hs)
    ctx.issues0 = issues
    for lvl, txt in issues:
        print("  [%s] %s" % (lvl, txt))
        if lvl in ("SOFT", "WARN"):
            ctx.warn("%s: %s" % (lvl, txt))
    ab = [t for l, t in issues if l == "ABORT"]
    if ab:
        raise SafetyError("hardware: " + "; ".join(ab))
    if hs["calibration_needed"]:
        print("\ncalibration_needed = True. O BRACO VAI SE MOVER para calibrar (calibracao automatica, cerca de 20 s).")
        r = ctx.ask("enter", "Area livre? Enter = calibrar, q = sair: ").lower()
        if r == "q":
            raise QuitRun()
        io.calibrate_auto()
        for _ in range(30):
            io.sleep(2.0)
            hs = io.hw_status()
            if not hs["calibration_needed"] and not hs["calibration_in_progress"]:
                break
        else:
            raise SafetyError("calibracao nao terminou em 60 s")
        print("Calibracao concluida.")
        ctx.hw0 = hs
    lat = []
    for _ in range(cfg.latency_n):
        a = io.now()
        io.joints()
        lat.append(io.now() - a)
    lat = np.array(lat)
    ctx.latency = dict(mean=float(lat.mean()), p95=float(np.percentile(lat, 95)), max=float(lat.max()))
    print("Latencia de get_joints (%d leituras): media %.1f ms, p95 %.1f ms, max %.1f ms" %
          (len(lat), lat.mean() * 1e3, np.percentile(lat, 95) * 1e3, lat.max() * 1e3))
    if lat.max() > 0.25:
        ctx.warn("latencia alta (max %.0f ms): confira o ping -t do cabo" % (lat.max() * 1e3))
    ok, info = io.probe_ik()
    if ok:
        print("inverse_kinematics responde (diferenca max %.4f rad): alvos serao checados contra os limites de junta." % info)
    else:
        ctx.warn("inverse_kinematics indisponivel (%s): alvos so checados contra area e z" % info)
    print("TCP (offset horizontal da ponta): (%.1f, %.1f, 0) mm. Padrao zero: rode a opcao de TCP (passo 4) para medir." %
          tuple(io.tcp_h))
    if io.tcp_h == (0.0, 0.0):
        ctx.warn("TCP = (0, 0, 0) mm (padrao): a ponta da caneta nao esta compensada")

    # primeiro movimento: SOBE em z sem mudar x, y (como o teste_zigzag)
    p = io.pose_mm()
    q = io.joints()
    print("Pose atual (mm, rad):", r2(p[:3]), r4(p[3:]))
    io.cur = list(p)
    z_to = max(p[2], cfg.z_safe_mm)
    if z_to > p[2] + 0.5:
        print("Primeiro movimento: SOBE de z = %.1f para %.1f mm, sem mudar x e y." % (p[2], z_to))
        r = ctx.ask("enter", "Confira o caminho livre acima do braco e aperte Enter (q = sair): ").lower()
        if r == "q":
            raise QuitRun()
        io.set_speed(cfg.speed_air)
        io.move_linear([p[0], p[1], z_to, p[3], p[4], p[5]], free_xy=True, ref_q=q, fallback_joint=True)
    else:
        print("Ja esta acima da altura segura (%.0f mm): sem subida." % cfg.z_safe_mm)
    ctx.phases["start"] = io.now() - t0


def step_initial(ctx):
    cfg, io = ctx.cfg, ctx.io
    banner("2 - ALTURA INICIAL")
    cx, cy = cfg.center
    ctx.z_init = ctx.ask_float("height", "Altura de partida em mm (Enter = %.0f): " % cfg.z_init_mm,
                               cfg.z_floor_mm + 20.0, cfg.z_ceiling_mm, cfg.z_init_mm)
    print("O robo vai ao centro da area (%.0f, %.0f) em z = %.0f mm, com a orientacao de desenho "
          "(pitch %.2f, yaw = atan2(y, x))." % (cx, cy, ctx.z_init, cfg.pitch))
    r = ctx.ask("enter", "Confira o caminho e aperte Enter (q = sair): ").lower()
    if r == "q":
        raise QuitRun()
    p = mkpose(ctx, cx, cy, ctx.z_init)
    io.set_speed(cfg.speed_air)
    io.move_linear(p, fallback_joint=True)
    ctx.init_pose = list(p)
    print("Ponto inicial guardado: x %.1f y %.1f z %.1f mm." % (p[0], p[1], p[2]))
    ctx.ask("enter", "Confirme que a caneta esta FIRME no suporte e aperte Enter: ")


def choose_area(ctx):
    cfg = ctx.cfg
    print("Area de desenho padrao: x %s, y %s (mm, base)." % (cfg.area_x, cfg.area_y))
    print("Os toques de altura serao no centro e nos 4 cantos da area escolhida.")
    for _ in range(10):
        r = ctx.ask("area", "Enter = area padrao, ou 'x0 x1 y0 y1' em mm: ")
        if r == "":
            return (cfg.area_x, cfg.area_y)
        try:
            v = [parse_num(a) for a in r.split()]
            assert len(v) == 4
            (x0, x1), (y0, y1) = (min(v[0], v[1]), max(v[0], v[1])), (min(v[2], v[3]), max(v[2], v[3]))
            assert cfg.area_x[0] <= x0 and x1 <= cfg.area_x[1] and cfg.area_y[0] <= y0 and y1 <= cfg.area_y[1]
            assert x1 - x0 >= 20 and y1 - y0 >= 20
            return ((x0, x1), (y0, y1))
        except (ValueError, AssertionError):
            print("  area invalida: precisa estar dentro de x %s y %s e ter pelo menos 20 mm de lado." %
                  (cfg.area_x, cfg.area_y))
    raise QuitRun()


def area_unreachable(ctx, area):
    """Pontos de toque cuja pose na altura inicial nao passa na checagem de area e de juntas (IK)."""
    bad = []
    for name, x, y in touch_points(area):
        try:
            p = mkpose(ctx, x, y, ctx.z_init)
            ctx.io.check_xyz(p)
            ctx.io.check_ik(p)
        except SafetyError as e:
            bad.append("%s (%.0f, %.0f): %s" % (name, x, y, e))
    return bad


def do_touch(ctx, idx, name, x, y):
    """Desce desde a altura inicial com as teclas de passo ate a caneta encostar; registra a altura real."""
    cfg, io = ctx.cfg, ctx.io
    print("\n--- TOQUE %d (%s): x %.1f y %.1f ---" % (idx, name, x, y))
    print(JOG_HELP_Z)
    print("  v = vai a (ultimo toque + 10 mm)   u = volta a altura inicial   ok = encostou   q = cancelar")
    z = ctx.z_init
    io.set_speed(cfg.speed_air)
    io.move_linear(mkpose(ctx, x, y, z), fallback_joint=True)
    last = [t for t in ctx.touches if t["idx"] != idx]
    z_top = ctx.z_init + cfg.touch_start_margin_mm
    n = 0
    while True:
        n += 1
        if n > 400:
            raise QuitRun()
        r = ctx.ask("touch", "z = %7.2f mm [%s] > " % (z, name)).lower()
        if r == "":
            continue
        if r == "q":
            raise CancelStep()
        if r == "ok":
            break
        speed = cfg.speed_contact
        if r == "u":
            znew, speed = ctx.z_init, cfg.speed_air
        elif r == "v":
            if not last:
                print("  ainda nao ha toque anterior.")
                continue
            znew, speed = min(last[-1]["z"] + 10.0, ctx.z_init), cfg.speed_air
        else:
            kind = parse_jog(r)
            if kind[0] != "d" or kind[1] != "z":
                print("  tecla nao reconhecida.")
                continue
            dz = kind[2]
            if abs(dz) > 20.0:
                print("  passo maximo de 20 mm.")
                continue
            znew = z + dz
        if znew < cfg.z_floor_mm:
            print("  recusado: z minimo %.0f mm (piso, CONFIRMAR)." % cfg.z_floor_mm)
            continue
        if znew > z_top:
            print("  recusado: acima de %.0f mm." % z_top)
            continue
        try:
            io.set_speed(speed)
            io.move_linear(mkpose(ctx, x, y, znew))
            z = znew
        except SafetyError as e:
            print("  recusado: %s" % e)
    pose = io.pose_mm(wait=cfg.read_wait_s)
    rec = dict(idx=idx, name=name, x=x, y=y, cmd_z=z, z=pose[2], pose=pose)
    ctx.touches = [t for t in ctx.touches if t["idx"] != idx] + [rec]
    ctx.touches.sort(key=lambda t: t["idx"])
    ctx.log.csv.row("toque", "%d %s" % (idx, name), alvo=[x, y, z], lido=pose, extra=dict(z_lido=pose[2]))
    print("  registrado: z real = %.2f mm (comandado %.2f)" % (pose[2], z))
    io.set_speed(cfg.speed_air)
    io.move_linear(mkpose(ctx, x, y, ctx.z_init))


def fit_and_choose(ctx):
    cfg, io = ctx.cfg, ctx.io
    pts = [(t["x"], t["y"], t["z"]) for t in ctx.touches]
    if len(pts) < 3:
        raise SafetyError("precisa de pelo menos 3 toques (tem %d)" % len(pts))
    pi, ph = fit_plane(pts, "inclinado"), fit_plane(pts, "horizontal")
    print("\nPLANO por minimos quadrados: z = %.3f + %.5f (x - 240) + %.5f y" % (pi.c, pi.a, pi.b))
    print("Inclinacao: %.3f graus | media das alturas (plano horizontal): %.3f mm" % (pi.tilt_deg, ph.c))
    rows = []
    for t, ri, rh in zip(ctx.touches, pi.resid, ph.resid):
        rows.append((t["idx"], t["name"], "%.1f" % t["x"], "%.1f" % t["y"], "%.2f" % t["z"],
                     "%+.3f" % ri, "%+.3f" % rh))
    print_table(["#", "ponto", "x", "y", "z lido", "resid. inclinado", "resid. horizontal"], rows)
    if len(pts) < 4:
        print("Com 3 toques o plano inclinado passa exatamente pelos pontos (residuo 0).")
    if pi.tilt_deg > cfg.tilt_warn_deg:
        ctx.warn("inclinacao %.2f graus acima de %.1f (CONFIRMAR): confira o papel e a caixa" % (pi.tilt_deg, cfg.tilt_warn_deg))
    if len(pts) > 3 and float(np.abs(pi.resid).max()) > cfg.resid_warn_mm:
        ctx.warn("residuo max %.2f mm acima de %.1f mm (CONFIRMAR): refaca o ponto pior (tecla a)" %
                 (float(np.abs(pi.resid).max()), cfg.resid_warn_mm))
    r = ctx.ask("plane_mode", "Plano: Enter = inclinado, h = horizontal (media): ").lower()
    plane = ph if r.startswith("h") else pi
    io.plane = plane
    ctx.plane_choice = plane.mode
    ctx.log.csv.row("plano", plane.mode, extra=plane.as_dict())
    print("Plano em uso: %s (inclinacao %.3f graus)." % (plane.mode, plane.tilt_deg))
    return plane


def step_heights(ctx, only=None):
    banner("3 - CALIBRACAO DE ALTURA (toques no papel)")
    t0 = ctx.io.now()
    if only is None:
        for _ in range(6):
            ctx.area = choose_area(ctx)
            bad = area_unreachable(ctx, ctx.area)
            if not bad:
                break
            print("  Estes pontos de toque nao sao alcancaveis na altura inicial: %s" % "; ".join(bad))
            print("  Escolha uma area menor.")
        else:
            raise SafetyError("nenhuma area alcancavel escolhida")
        pts = touch_points(ctx.area)
        todo = list(enumerate(pts, start=1))
    else:
        pts = touch_points(ctx.area)
        todo = [(i, pts[i - 1]) for i in only]
    try:
        for idx, (name, x, y) in todo:
            do_touch(ctx, idx, name, x, y)
    except CancelStep:
        print("Calibracao de altura cancelada.")
        if len(ctx.touches) < 3:
            raise SafetyError("calibracao de altura incompleta (menos de 3 toques)")
    plane = fit_and_choose(ctx)
    cx, cy = ctx.cfg.center
    ctx.io.set_speed(ctx.cfg.speed_air)
    ctx.io.move_linear(mkpose(ctx, cx, cy, ctx.z_init))
    ctx.phases["heights"] = ctx.phases.get("heights", 0.0) + ctx.io.now() - t0
    return plane


def step_tcp(ctx):
    cfg, io = ctx.cfg, ctx.io
    banner("4 - TCP HORIZONTAL (opcional)")
    print("Mede o deslocamento horizontal da ponta da caneta em relacao ao eixo do punho.")
    print("1) Marque um ponto X no papel perto de (%.0f, %.0f). 2) Leve a ponta ate o X (a ~1 mm do papel)." % cfg.center)
    print("3) O punho gira %.0f graus em yaw e voce leva a ponta ao mesmo X de novo. O script calcula o offset." % cfg.tcp_rot_deg)
    print("Teclas: x+1.5  x-0.5  y+2  y-0.3  z-1 (mm, relativos) | 1..6 = z (10/1/0,1) | ok = a ponta esta no X | q = cancelar")
    r = ctx.ask("enter", "Enter = iniciar, p = pular: ").lower()
    if r == "p":
        print("TCP pulado: offset atual (%.2f, %.2f) mm." % tuple(io.tcp_h))
        return
    t0 = io.now()
    cx, cy = cfg.center
    A = yaw_at(cfg, cx, cy)
    old_tcp = tuple(io.tcp_h)
    io.tcp_h = (0.0, 0.0)             # jog em coordenadas da referencia do robo
    zc = io.plane.z(cx, cy) + cfg.tcp_clear_mm

    def jog(label, base):
        p = list(base)
        n = 0
        while True:
            n += 1
            if n > 300:
                raise QuitRun()
            s = ctx.ask("tcp_jog", "[%s] x %.1f y %.1f z %.1f > " % (label, p[0], p[1], p[2])).lower()
            if s == "":
                continue
            if s == "ok":
                return io.pose_mm(wait=cfg.read_wait_s)
            if s == "q":
                raise CancelStep()
            k = parse_jog(s, allow_xy=True)
            if k[0] != "d":
                print("  tecla nao reconhecida.")
                continue
            ax, d = k[1], k[2]
            if abs(d) > 20.0:
                print("  passo maximo de 20 mm.")
                continue
            q = list(p)
            q["xyz".index(ax)] += d
            if abs(q[0] - base[0]) > 40 or abs(q[1] - base[1]) > 40:
                print("  recusado: mais de 40 mm do ponto de partida.")
                continue
            if q[2] < io.plane.z(q[0], q[1]) + 0.5:
                print("  recusado: a ponta tem que ficar pelo menos 0,5 mm acima do plano.")
                continue
            try:
                io.set_speed(cfg.speed_contact)
                io.move_linear(q)
                p = q
            except SafetyError as e:
                print("  recusado: %s" % e)

    try:
        retract_ok = io.cur is not None
        if retract_ok and io.cur[2] < io.plane.z(io.cur[0], io.cur[1]) + cfg.travel_clear_mm:
            vertical_to(ctx, io.plane.z(io.cur[0], io.cur[1]) + cfg.travel_clear_mm)
        go(ctx, cx, cy, zc, cfg.speed_air, yaw=A)
        PA = jog("yaw A = %.1f graus" % math.degrees(A), io.cur)
        print("Pose A lida: x %.2f y %.2f z %.2f" % tuple(PA[:3]))
        rot = math.radians(cfg.tcp_rot_deg)
        q = list(io.cur)
        q[5] = A + rot
        io.set_speed(cfg.speed_contact)
        io.move_linear(q)
        print("Punho girou %.0f graus em yaw. Leve a ponta ao MESMO X." % cfg.tcp_rot_deg)
        PB = jog("yaw A+%.0f graus" % cfg.tcp_rot_deg, io.cur)
        print("Pose B lida: x %.2f y %.2f z %.2f" % tuple(PB[:3]))
        c, s = math.cos(rot), math.sin(rot)
        M = np.array([[1 - c, s], [-s, 1 - c]])               # I - Rz(rot)
        w = np.linalg.solve(M, np.array([PB[0] - PA[0], PB[1] - PA[1]]))
        ca, sa = math.cos(A), math.sin(A)
        u = ca * w[0] + sa * w[1]
        v = -sa * w[0] + ca * w[1]
        mag = math.hypot(u, v)
        print("\nOffset horizontal da ponta: u = %+.2f mm (ao longo do yaw), v = %+.2f mm (lateral) | modulo %.2f mm" %
              (u, v, mag))
        print("No mundo, com yaw A: dx %+.2f dy %+.2f mm." % (w[0], w[1]))
        apply = True
        if mag > cfg.tcp_warn_mm:
            ctx.warn("offset TCP %.1f mm acima de %.0f mm (CONFIRMAR): confira o X e refaca" % (mag, cfg.tcp_warn_mm))
            apply = ctx.ask("yesno", "Aplicar mesmo assim? (s/N): ").lower() == "s"
        if apply:
            io.tcp_h = (float(u), float(v))
            ctx.tcp = dict(u=float(u), v=float(v), mag=float(mag), A=A, PA=PA, PB=PB, rot_deg=cfg.tcp_rot_deg, applied=True)
            print("TCP aplicado: (%.2f, %.2f, 0) mm. As figuras seguintes compensam a ponta em cada yaw." % (u, v))
        else:
            io.tcp_h = old_tcp
            ctx.tcp = dict(u=float(u), v=float(v), mag=float(mag), A=A, PA=PA, PB=PB, rot_deg=cfg.tcp_rot_deg, applied=False)
        ctx.log.csv.row("tcp", "offset", alvo=None, lido=PA + PB, extra=ctx.tcp)
        # volta o punho ao yaw de desenho e sobe
        q = list(io.cur)
        q[5] = A
        io.move_linear(q)
        vertical_to(ctx, io.plane.z(io.cur[0], io.cur[1]) + cfg.travel_clear_mm, cfg.speed_air)
    except CancelStep:
        io.tcp_h = old_tcp
        print("TCP cancelado: offset mantido em (%.2f, %.2f)." % tuple(io.tcp_h))
        try:
            vertical_to(ctx, io.plane.z(io.cur[0], io.cur[1]) + cfg.travel_clear_mm, cfg.speed_air)
        except Exception:
            pass
    except BaseException:
        if io.tcp_h == (0.0, 0.0):
            io.tcp_h = old_tcp          # erro no meio do modulo: volta ao offset anterior
        raise
    ctx.phases["tcp"] = ctx.phases.get("tcp", 0.0) + io.now() - t0


# ----------------------------------------------------------------------------
# Menu de figuras
# ----------------------------------------------------------------------------
def get_center(ctx, spec, params):
    cfg = ctx.cfg
    name, plist, build = spec
    d = cfg.center
    for _ in range(12):
        r = ctx.ask("center", "Centro x y em mm (Enter = %g %g, q = cancelar): " % d)
        if r.lower() == "q":
            return None
        if r == "":
            c = d
        else:
            try:
                v = [parse_num(a) for a in r.replace(";", " ").split()]
                assert len(v) == 2
                c = (v[0], v[1])
            except (ValueError, AssertionError):
                print("  digite dois numeros: x y")
                continue
        plan = build(c, params)
        if plan_fits(plan, ctx.area):
            return c
        pts = np.array(plan_points(plan))
        print("  NAO CABE na area x %s y %s: a figura iria de x %.1f a %.1f e y %.1f a %.1f." %
              (ctx.area[0], ctx.area[1], pts[:, 0].min(), pts[:, 0].max(), pts[:, 1].min(), pts[:, 1].max()))
        mx = max_fit(spec, params, c, ctx.area)
        if mx is None:
            print("  Nem o tamanho minimo cabe com esse centro. Escolha outro centro.")
        else:
            print("  Maximo possivel nesse centro (mesma proporcao): %s" % ", ".join("%g" % a for a in mx))
        print("  Digite outro centro (ou q para cancelar).")
    return None


def do_measure(ctx, fig, center):
    cfg = ctx.cfg
    n, sp = cfg.meas_n, cfg.meas_spacing_mm
    cmd = (n - 1) * sp
    print("\nMEDICAO COM REGUA. Eixos: x = para longe da base do robo, y = para a esquerda vista da base.")
    print("Mede a distancia entre os CENTROS das cruzes extremas. Comandado: %.1f mm em x e %.1f mm em y." % (cmd, cmd))
    mx = ctx.ask_float("measure", "Distancia medida em x (mm): ", 1.0, 1000.0, None)
    my = ctx.ask_float("measure", "Distancia medida em y (mm): ", 1.0, 1000.0, None)
    dev = ctx.ask("measure", "Desvio opcional do centro da grade, 'dx dy' em mm (Enter pula): ")
    rec = dict(tag=fig["tag"], cmd_x=cmd, cmd_y=cmd, meas_x=mx, meas_y=my,
               err_x=mx - cmd, err_y=my - cmd, scale_x=mx / cmd, scale_y=my / cmd, dev=None)
    try:
        v = [parse_num(a) for a in dev.split()]
        if len(v) == 2:
            rec["dev"] = v
    except ValueError:
        pass
    ctx.measure.append(rec)
    ctx.log.csv.row("medida", fig["tag"], extra=rec)
    print("Erro de escala: x %+.2f mm (%+.2f %%), y %+.2f mm (%+.2f %%)%s" %
          (rec["err_x"], (rec["scale_x"] - 1) * 100, rec["err_y"], (rec["scale_y"] - 1) * 100,
           (" | desvio do centro dx %+.2f dy %+.2f mm" % tuple(rec["dev"])) if rec["dev"] else ""))


MENU_TEXT = """
Figuras (todas no plano calibrado):
  q Quadrado   r Retangulo   t Triangulo equilatero   c Circulo
  z Zigue-zague COM corte   s Zigue-zague SEM corte   m Padrao de medicao (grade 3x3 de cruzes)
  Enter = repete a ultima figura
Ajustes:  a refaz alturas (toques)   k mede o TCP   u pressao (mm)   v registro de vertices on/off
          y yaw tangente/fixo   i estado atual   h ajuda   f FIM (sobe e volta ao ponto inicial)
Parada: p ou Esc entre movimentos, Ctrl+C. IMEDIATA = BOTAO FISICO / FONTE."""


def show_state(ctx):
    cfg, io = ctx.cfg, ctx.io
    pl = io.plane
    print("\nESTADO: altura inicial %.0f mm | plano %s (inclinacao %.3f graus, z(240,0) = %.2f mm)" %
          (ctx.z_init, pl.mode, pl.tilt_deg, pl.z(240.0, 0.0)))
    print("pressao %.2f mm (zigzag %.2f mm abaixo do plano) | yaw %s | registro de vertices %s | TCP (%.2f, %.2f) mm" %
          (cfg.press_mm, cfg.press_mm + cfg.zig_extra_mm, cfg.yaw_mode, "ON" if cfg.register_vertices else "OFF",
           io.tcp_h[0], io.tcp_h[1]))
    print("area %s | figuras desenhadas: %d | vertices registrados: %d | trajetorias: %s" %
          (ctx.area, len(ctx.figures), len(ctx.regs), dict(io.traj_used) or "nenhuma"))


def step_menu(ctx):
    cfg, io = ctx.cfg, ctx.io
    table = figure_table(cfg)
    banner("5 - DESENHOS")
    print(MENU_TEXT)
    while True:
        r = ctx.ask("menu", "\nEscolha: ").lower()
        if r == "f":
            return
        if r == "h":
            print(MENU_TEXT)
        elif r == "i":
            show_state(ctx)
        elif r == "v":
            cfg.register_vertices = not cfg.register_vertices
            print("Registro de vertices: %s" % ("ON (para 1.5 s e le a pose em cada vertice)" if cfg.register_vertices else "OFF"))
        elif r == "y":
            cfg.yaw_mode = "fixed" if cfg.yaw_mode == "tangent" else "tangent"
            print("Yaw: %s%s" % (cfg.yaw_mode, " (%.3f rad)" % cfg.yaw_fixed if cfg.yaw_mode == "fixed" else " = atan2(y, x)"))
        elif r == "u":
            mx = cfg.max_below_mm - cfg.zig_extra_mm
            cfg.press_mm = ctx.ask_float("param", "Pressao em mm abaixo do plano (0 a %.1f, atual %.2f): " % (mx, cfg.press_mm),
                                         0.0, mx, cfg.press_mm)
            print("Pressao: %.2f mm (incisao/figuras) e %.2f mm (zigue-zague)." % (cfg.press_mm, cfg.press_mm + cfg.zig_extra_mm))
        elif r == "a":
            print("Toques atuais:")
            for t in ctx.touches:
                print("  %d %-12s z = %.2f mm" % (t["idx"], t["name"], t["z"]))
            w = ctx.ask("which", "Qual refazer? numero, 'todos', Enter = cancelar: ").lower()
            try:
                if w == "todos":
                    step_heights(ctx)
                elif w.isdigit() and 1 <= int(w) <= len(touch_points(ctx.area)):
                    step_heights(ctx, only=[int(w)])
                else:
                    print("Nada refeito.")
            except (SafetyError, PanicStop) as e:
                print("Reajuste interrompido: %s" % e)
                io.rise_safe()
        elif r == "k":
            try:
                step_tcp(ctx)
            except (SafetyError, PanicStop) as e:
                print("TCP interrompido: %s" % e)
                io.rise_safe()
        elif r == "" or r in table:
            if r == "":
                if ctx.last_fig is None:
                    print("Ainda nao ha figura para repetir.")
                    continue
                key, spec, params, center = ctx.last_fig
            else:
                key, spec = r, table[r]
                name, plist, build = spec
                params = []
                for (label, lo, hi, dflt) in plist:
                    pr = "%s (%g a %g%s): " % (label, lo, hi, ", Enter = %g" % dflt if dflt is not None else "")
                    params.append(ctx.ask_float("param", pr, lo, hi, dflt))
                center = get_center(ctx, spec, params)
                if center is None:
                    print("Figura cancelada.")
                    continue
            fig = run_figure(ctx, key, spec, params, center)
            if key == "m" and fig["status"] == "ok":
                do_measure(ctx, fig, center)
        else:
            print("Tecla invalida. h = ajuda.")


def step_finish(ctx):
    cfg, io = ctx.cfg, ctx.io
    banner("6 - FIM: sobe e volta ao ponto inicial")
    if ctx.init_pose is None:
        io.rise_safe()
        return
    try:
        p = io.pose_mm()
        io.cur = list(p)
        z = max(ctx.z_init, io.rise_z(p))
        io.set_speed(cfg.speed_contact)
        if z > p[2] + 0.5:
            io.move_linear([p[0], p[1], z, p[3], p[4], p[5]], free_xy=True)
        io.set_speed(cfg.speed_air)
        io.move_linear(ctx.init_pose, free_xy=True, fallback_joint=True)
        print("De volta ao ponto inicial: x %.1f y %.1f z %.1f mm." % tuple(ctx.init_pose[:3]))
    except Exception as e:
        print("Nao consegui voltar ao ponto inicial (%s). Mova o braco manualmente." % e)
    ctx.ended = True


# ----------------------------------------------------------------------------
# Resumo do run
# ----------------------------------------------------------------------------
def _pyniryo_version():
    try:
        from importlib.metadata import version
        return version("pyniryo")
    except Exception:
        return "?"


def _fig_stats(fig):
    if not fig["regs"]:
        return None
    e = np.array([r["err"][:3] for r in fig["regs"]])
    exy = np.hypot(e[:, 0], e[:, 1])
    return dict(n=len(e), mean_xy=float(exy.mean()), max_xy=float(exy.max()), dx=float(e[:, 0].mean()),
                dy=float(e[:, 1].mean()), dz=float(e[:, 2].mean()))


def summarize_run(ctx):
    cfg, io = ctx.cfg, ctx.io
    L, pend = [], []
    sim = io.sim
    L.append("SEGURANCA E REGRA DA GARRA")
    g_sim = getattr(io.r, "gripper_calls", None)
    L.append("  chamadas de garra barradas pelo script: %d | chamadas de garra que chegaram ao robo%s: %s" %
             (io.blocked_calls, " falso" if sim else "", g_sim if g_sim is not None else "n/a (robo real: a guarda impede)"))
    L.append("  chamadas ao robo por tipo: " + ", ".join("%s %d" % kv for kv in sorted(io.calls.items())))
    L.append("  velocidades: ar %d%%, contato %d%% | espera de leitura %.1f s so nas medicoes" %
             (cfg.speed_air, cfg.speed_contact, cfg.read_wait_s))
    L.append("")
    L.append("FUNCAO DE TRAJETORIA")
    L.append("  usadas: %s" % (dict(io.traj_used) or "nenhuma"))
    L.append("  desativadas por erro: %s" % (io.traj_disabled or "nenhuma"))
    for fn, msg in io.traj_errors:
        pend.append("trajetoria %s falhou: %s" % (fn, msg))
    L.append("")
    L.append("PRE-CHECAGEM")
    if ctx.hw0:
        hs = ctx.hw0
        L.append("  Raspberry %.1f C | motores (max) %.1f C | hardware_version %s | calibration_needed %s" %
                 (hs["rpi_temp"], max(hs["motor_temps"]) if hs["motor_temps"] else float("nan"),
                  hs["hardware_version"], hs["calibration_needed"]))
        L.append("  erros de hardware: %s | error_message: %r" %
                 ([(n, e) for n, e in zip(hs["motor_names"], hs["hw_errors"]) if _is_err(e)] or "nenhum", hs["error_message"]))
    if ctx.latency:
        L.append("  latencia get_joints: media %.1f ms, p95 %.1f ms, max %.1f ms" %
                 (ctx.latency["mean"] * 1e3, ctx.latency["p95"] * 1e3, ctx.latency["max"] * 1e3))
    L.append("  inverse_kinematics: %s" % io.ik_ok)
    L.append("")
    L.append("ALTURA INICIAL E PONTO INICIAL")
    if ctx.z_init is not None:
        L.append("  altura inicial: %.1f mm | ponto inicial (referencia): x %.1f y %.1f z %.1f mm" %
                 ((ctx.z_init,) + tuple(ctx.init_pose[:3])))
    L.append("")
    L.append("TOQUES DE ALTURA (z lido 1.5 s depois de parar)")
    for t in ctx.touches:
        L.append("  %d %-12s x %7.1f y %7.1f  z comandado %7.2f  z lido %7.2f mm" %
                 (t["idx"], t["name"], t["x"], t["y"], t["cmd_z"], t["z"]))
    pl = io.plane
    if pl is not None:
        L.append("PLANO: modo %s | z = %.3f + %.5f (x-240) + %.5f y | inclinacao %.3f graus" % (pl.mode, pl.c, pl.a, pl.b, pl.tilt_deg))
        L.append("  residuos por ponto (mm): " + ", ".join("%+.3f" % r for r in pl.resid))
        pts = [(t["x"], t["y"], t["z"]) for t in ctx.touches]
        if len(pts) >= 3:
            pi = fit_plane(pts, "inclinado")
            L.append("  (plano inclinado ajustado: inclinacao %.3f graus, residuo max %.3f mm; media das alturas %.2f mm)" %
                     (pi.tilt_deg, float(np.abs(pi.resid).max()), float(np.mean([p[2] for p in pts]))))
    else:
        pend.append("plano nao calibrado")
    L.append("")
    L.append("TCP HORIZONTAL")
    if ctx.tcp:
        L.append("  u %+.2f mm, v %+.2f mm, modulo %.2f mm (giro %.0f graus, yaw A %.1f graus) | aplicado: %s" %
                 (ctx.tcp["u"], ctx.tcp["v"], ctx.tcp["mag"], ctx.tcp["rot_deg"], math.degrees(ctx.tcp["A"]), ctx.tcp["applied"]))
        L.append("  pose A lida %s | pose B lida %s" % (r2(ctx.tcp["PA"][:3]), r2(ctx.tcp["PB"][:3])))
    else:
        L.append("  nao medido: offset em uso (%.2f, %.2f, 0) mm" % tuple(io.tcp_h))
        pend.append("TCP horizontal nao medido (offset zero)")
    L.append("")
    L.append("FIGURAS DESENHADAS (%d)" % len(ctx.figures))
    for f in ctx.figures:
        st = _fig_stats(f)
        L.append("  %s %s | params %s | centro (%.1f, %.1f) | pressao %.2f mm | yaw %s | registro %s | TCP (%.2f, %.2f)" %
                 (f["tag"], f["name"], f["params"], f["center"][0], f["center"][1], f["press"], f["yaw_mode"],
                  "on" if f["register"] else "off", f["tcp"][0], f["tcp"][1]))
        L.append("      status: %s | tempo %.1f s | trajetorias: %s | toques: %d" %
                 (f["status"], f["t_wall"], dict(f["traj"]) or "nenhuma", f["n_touches"]))
        if st:
            L.append("      vertices registrados %d | erro xy medio %.2f mm, max %.2f mm | vies dx %+.2f dy %+.2f dz %+.2f mm" %
                     (st["n"], st["mean_xy"], st["max_xy"], st["dx"], st["dy"], st["dz"]))
        if f["status"] != "ok":
            pend.append("figura %s: %s" % (f["tag"], f["status"]))
    if ctx.regs:
        L.append("")
        L.append("VERTICES REGISTRADOS (erro = lido - comandado, referencia do robo; dz inclui o apoio da ponta no papel)")
        for r in ctx.regs:
            L.append("  %-6s %-28s dx %+6.2f dy %+6.2f dz %+6.2f mm" % (r["fig"][:6], r["label"], r["err"][0], r["err"][1], r["err"][2]))
    if ctx.measure:
        L.append("")
        L.append("MEDIDAS DIGITADAS (regua)")
        for m in ctx.measure:
            L.append("  %s: x medido %.2f (comandado %.1f) erro %+.2f mm (%+.2f %%) | y medido %.2f erro %+.2f mm (%+.2f %%)%s" %
                     (m["tag"], m["meas_x"], m["cmd_x"], m["err_x"], (m["scale_x"] - 1) * 100, m["meas_y"],
                      m["err_y"], (m["scale_y"] - 1) * 100,
                      (" | desvio do centro %+.2f %+.2f mm" % tuple(m["dev"])) if m["dev"] else ""))
    L.append("")
    L.append("TEMPOS (s)")
    L.append("  " + ", ".join("%s %.1f" % kv for kv in ctx.phases.items()) +
             " | figuras: " + ", ".join("%s %.1f" % (f["tag"], f["t_wall"]) for f in ctx.figures))
    return L, pend


def write_run_summary(ctx, final=True):
    try:
        io, cfg = ctx.io, ctx.cfg
        L = []
        L.append("RESUMO DO RUN | SUTURA | desenho_caneta.py | %s" % SCRIPT_VERSION)
        L.append("data/hora: %s | modo: %s | ip: %s" % (datetime.datetime.now().isoformat(timespec="seconds"),
                                                       "SIMULACAO (nada veio do robo)" if io.sim else "ROBO REAL", cfg.ip))
        L.append("python %s | pyniryo %s | numpy %s" % (sys.version.split()[0], _pyniryo_version(), np.__version__))
        L.append("pasta do run: %s | duracao ate agora: %.1f min | estado: %s" %
                 (ctx.log.dir, (time.time() - ctx.t_start) / 60.0, "FINAL" if final else "PARCIAL (run em andamento)"))
        L.append("")
        summ, pend = summarize_run(ctx)
        L += summ
        L.append("")
        L.append("PENDENCIAS / AVISOS DETECTADOS")
        L += ["  - " + w for w in ctx.warnings] + ["  - " + p for p in pend]
        if not ctx.warnings and not pend:
            L.append("  (nenhum)")
        L.append("")
        L.append("CONFIG USADO")
        L.append(json.dumps(asdict(cfg), default=_json_default))
        L.append("")
        L.append("===== SAIDA COMPLETA DO CONSOLE =====")
        console = ""
        if ctx.console_path and os.path.exists(ctx.console_path):
            with open(ctx.console_path, encoding="utf-8", errors="replace") as f:
                console = f.read()
        path = os.path.join(ctx.log.dir, "resumo_run.txt")
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(L) + "\n" + console)
        return path
    except Exception as e:
        print("Aviso: nao consegui gerar resumo_run.txt (%s)" % e)
        return None


# ----------------------------------------------------------------------------
# main
# ----------------------------------------------------------------------------
def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Teste de desenho com caneta no Ned 1 (SUTURA)")
    ap.add_argument("--sim", action="store_true", help="robo falso com operador automatico (sem hardware)")
    ap.add_argument("--sim-manual", action="store_true", help="robo falso, voce digita as teclas")
    ap.add_argument("--ip", default=None)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="draw_runs")
    ap.add_argument("--sim-fault", choices=["temp", "calib", "traj1", "traj2"], default=None,
                    help="injeta falha no --sim: temp, calib, traj1 (poses falha), traj2 (as duas funcoes falham)")
    return ap.parse_args(argv)


def build_robot(args, cfg):
    sim = args.sim or args.sim_manual
    if sim:
        r = SimNed(args.seed, args.sim_fault if args.sim_fault in ("temp", "calib") else None)
        if args.sim_fault == "traj1":
            r.fail_traj["poses"] = 1
        if args.sim_fault == "traj2":
            r.fail_traj["poses"] = 1
            r.fail_traj["poses_and_joints"] = 1
        print("MODO SIMULACAO: nada abaixo veio do robo real.")
        return RobotIO(cfg, lambda: r, sim=True)
    print("Testando o socket %s:%d ..." % (cfg.ip, cfg.port))
    ok, err = check_socket(cfg.ip, cfg.port, cfg.connect_tries, cfg.connect_wait_s)
    if not ok:
        raise ConnectionError(str(err))

    def connect():
        from pyniryo import NiryoRobot
        return NiryoRobot(cfg.ip)
    return RobotIO(cfg, connect, sim=False)


def connect_help(cfg, e):
    print("\nNAO CONSEGUI CONECTAR AO ROBO em %s:%d (%s: %s)" % (cfg.ip, cfg.port, type(e).__name__, e))
    print("Verifique, nesta ordem:")
    print("  1. ping %s responde?  (PC em 169.254.200.10 / 255.255.0.0, sem gateway: ipconfig)" % cfg.ip)
    print("  2. Test-NetConnection %s -Port %d   (TcpTestSucceeded deve ser True)" % (cfg.ip, cfg.port))
    print("  3. outro programa conectado ao robo? (Get-Process python; Niryo Studio aberto?)")
    print("  4. robo ligado e com LED normal; se travou, desligue/ligue a fonte e espere o boot completo")
    print("  5. alternativa: hotspot do robo, python desenho_caneta.py --ip 10.10.10.10")


def main(argv=None):
    args = parse_args(argv)
    cfg = Config()
    if args.ip:
        cfg.ip = args.ip
    try:
        io = build_robot(args, cfg)
    except Exception as e:
        connect_help(cfg, e)
        return 4
    sim = io.sim
    log = RunLog(args.out, sim)
    operator = SimOperator() if args.sim else None
    ctx = Ctx(cfg, io, log, args, operator)
    ctx.console_path = os.path.join(log.dir, "console.log")
    console_f = open(ctx.console_path, "w", encoding="utf-8")
    real_out, real_err = sys.stdout, sys.stderr
    sys.stdout, sys.stderr = Tee(real_out, console_f), Tee(real_err, console_f)
    print("desenho_caneta.py %s | %s" % (SCRIPT_VERSION, "SIMULACAO" if sim else "ROBO REAL em " + cfg.ip))
    print("Pasta deste run:", log.dir)
    print("LEMBRETE: parada imediata = BOTAO FISICO / FONTE. A PyNiryo 1.0.5 nao tem funcao de stop.")
    code = 0
    in_step = "inicio"
    try:
        step_start(ctx)
        in_step = "altura inicial"
        step_initial(ctx)
        in_step = "alturas"
        step_heights(ctx)
        in_step = "tcp"
        r = ctx.ask("enter", "\nTCP horizontal agora? t = medir, Enter = pular (depois, tecla k no menu): ").lower()
        if r == "t":
            step_tcp(ctx)
        else:
            print("TCP pulado: offset (%.2f, %.2f, 0) mm." % tuple(io.tcp_h))
        in_step = "menu"
        try:
            step_menu(ctx)
        except KeyboardInterrupt:
            print("\nCtrl+C no menu: indo para o fim.")
        in_step = "fim"
        step_finish(ctx)
    except HardStop:
        io.panic()
        code = 3
    except PanicStop:
        io.rise_safe()
        code = 3
    except KeyboardInterrupt:
        print("\nInterrompido (%s)." % in_step)
        io.rise_safe()
        code = 3
    except RobotTimeout as e:
        print("\nERRO: %s." % e)
        print(RobotIO.HANG_HINT)
        print("Encerrando sem enviar mais comandos.")
        code = 5
    except SafetyError as e:
        print("\nSEGURANCA (%s): %s" % (in_step, e))
        io.rise_safe()
        code = 2
    except QuitRun:
        print("\nSaindo a pedido.")
        try:
            step_finish(ctx)
        except Exception:
            pass
    except Exception as e:
        import traceback
        traceback.print_exc()
        print("\nERRO (%s): %s: %s\nCopie esta mensagem completa para analise." % (in_step, type(e).__name__, e))
        io.rise_safe()
        code = 1
    finally:
        try:
            print("Conexao encerrada. Logs em", log.dir)
        finally:
            log.close()
            io.close()
            path = write_run_summary(ctx, final=True)
            if path:
                print("\n>>> Resumo do run: %s" % path)
            sys.stdout, sys.stderr = real_out, real_err
            try:
                console_f.close()
            except Exception:
                pass
    return code


if __name__ == "__main__":
    sys.exit(main())
