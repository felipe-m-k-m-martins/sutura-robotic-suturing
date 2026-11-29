# calib_ned.py - SUTURA
# Suite de calibracao do Niryo Ned 1 (software 3.1.1, PyNiryo 1.0.5), lado PC.
# Modulos implementados: C0..C5 (sem caneta). C6..C10 ainda nao implementados.
#
# Como rodar (PowerShell, na pasta do script):
#   python calib_ned.py            robo real (confira ping -t estavel antes)
#   python calib_ned.py --sim      robo falso, testa toda a logica sem o robo
#   python calib_ned.py --sim --yes --only C0,C1,C2,C3,C4,C5   roda em sequencia sem perguntas
#
# O que o script NUNCA faz: alterar software, ROS ou arquivos do robo.
# Parada de emergencia: a PyNiryo 1.0.5 NAO tem funcao de parar o movimento em
# curso. Ctrl+C (ou a tecla p / Esc entre movimentos) encerra o script e tenta
# subir para o z seguro depois que o movimento atual terminar. Para parar na
# hora, use o botao fisico / desligue a fonte.
#
# Texto sem acentos de proposito (console do Windows).

import argparse
import csv
import datetime
import json
import math
import os
import sys
import threading
import time
from dataclasses import dataclass, field, asdict

import numpy as np

try:
    import msvcrt            # so existe no Windows
except ImportError:
    msvcrt = None


# ----------------------------------------------------------------------------
# CONFIG. Tudo que nao foi medido ainda esta marcado CONFIRMAR.
# ----------------------------------------------------------------------------
@dataclass
class Config:
    ip: str = "169.254.200.200"
    speed_pct: int = 30                      # velocidade padrao 
    settle_s: float = 0.5                    # espera antes de ler (regra dos testes; C3 pode revisar)
    home: list = field(default_factory=lambda: [0.0, 0.5, -1.25, 0.0, 0.0, 0.0])
    rest_ref: list = field(default_factory=lambda: [0.007, 0.599, -1.336, 0.0, 0.0, -0.010])  # repouso medido
    rest_tol_rad: float = 0.02               # CONFIRMAR: so para destacar no C1

    # limites de junta para ALVOS (rad), tabela conservadora
    joint_limits: list = field(default_factory=lambda: [
        (-2.80, 2.80),    # J1
        (-1.73, 0.60),    # J2
        (-1.24, 1.39),    # J3
        (-1.99, 1.99),    # J4
        (-1.82, 1.82),    # J5
        (-2.43, 2.43),    # J6
    ])
    joint_tol: float = 1e-6                  # tolerancia numerica nos limites
    joint_read_margin: float = 0.05          # aviso se a junta LIDA passar do limite + margem

    # caixa de trabalho 6A (so no ar, sem contato), base, metros 
    box_x: tuple = (0.18, 0.30)
    box_y: tuple = (-0.10, 0.10)
    box_z: tuple = (0.12, 0.25)
    z_min_safe: float = 0.10
    z_travel: float = 0.20                   # CONFIRMAR: z usado para subir no panico (dentro da caixa)

    # orientacao fixa de desenho (roll e yaw lidos de teste_unidirecional/teste_zigzag)
    roll: float = 0.0
    pitch: float = 1.50
    yaw: float = 0.0

    # temperaturas 
    motor_warn: float = 55.0
    motor_abort: float = 65.0
    rpi_warn: float = 70.0
    rpi_abort: float = 75.0

    watch_s: float = 8.0                     # aviso se um comando simples ao robo nao responder em tantos s
    watch_move_s: float = 40.0               # idem para movimentos e calibracao
    hw_check_every_moves: int = 40           # checagem leve de hardware durante modulos longos
    latency_n: int = 20

    # C1
    calib_timeout_s: float = 120.0           # CONFIRMAR

    # C2
    c2_amps: tuple = (0.1, 0.3, 0.6)         # definido
    c2_n: int = 5                            # definido
    c2_prepoint_rad: float = 0.15            # CONFIRMAR: recuo para chegar por cada sentido
    comp_min_rad: float = 0.003              # CONFIRMAR: abaixo disso nao vale compensar
    comp_gain_frac: float = 0.30             # CONFIRMAR: reducao minima do RMS para recomendar

    # C3
    c3_dt: float = 0.05                      # definido
    c3_window: float = 1.5                   # definido
    c3_n: int = 5                            # CONFIRMAR
    c3_tol_mm: float = 0.10                  # CONFIRMAR: tolerancia de "estavel" na pose
    c3_tol_rad: float = 0.0005               # CONFIRMAR: tolerancia de "estavel" nas juntas
    c3_margin_s: float = 0.05                # CONFIRMAR: folga somada ao pior tempo

    # C4
    c4_grid: tuple = (5, 5)                  # definido
    c4_n: int = 5                            # definido
    c4_z: float = 0.18                       # CONFIRMAR: z da grade (dentro da caixa)
    approach_d: float = 0.01                 # pre-ponto de 1 cm (como em teste_unidirecional)
    c4_dists: tuple = (0.002, 0.005, 0.010, 0.020)   # CONFIRMAR: varredura de distancia do pre-ponto
    c4_dist_tol_mm: float = 0.05             # CONFIRMAR

    # C5
    c5_warn_mean_rad: float = 0.30           # CONFIRMAR: giro do punho (J4-J6) em relacao ao centro; a J6 gira junto com a J1 para manter o yaw
    c5_warn_range_rad: float = 0.03          # CONFIRMAR: variacao do punho no mesmo ponto (inclui o efeito do sentido de chegada)


class SafetyError(Exception):
    pass


class PanicStop(Exception):
    pass


class QuitSuite(Exception):
    pass


# ----------------------------------------------------------------------------
# Utilidades
# ----------------------------------------------------------------------------
def banner(txt):
    print("\n" + "=" * 74)
    print(txt)
    print("=" * 74)


def jdump(obj):
    return json.dumps(obj, default=_json_default)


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


def r4(v):
    return [round(float(a), 4) for a in v]


def stat(a):
    a = np.asarray(a, dtype=float)
    if a.size == 0:
        return dict(n=0, mean=None, std=None, max=None)
    return dict(n=int(a.size), mean=float(a.mean()),
                std=float(a.std(ddof=1)) if a.size > 1 else 0.0,
                max=float(np.abs(a).max()))


def print_table(headers, rows, widths=None):
    if widths is None:
        widths = [max(len(str(h)), *(len(str(r[i])) for r in rows)) if rows else len(str(h))
                  for i, h in enumerate(headers)]
    print("  ".join(str(h).rjust(w) for h, w in zip(headers, widths)))
    for r in rows:
        print("  ".join(str(c).rjust(w) for c, w in zip(r, widths)))


# ----------------------------------------------------------------------------
# Log: CSV por modulo + resumo JSON, em calib_runs/<data_hora>/
# ----------------------------------------------------------------------------
class CsvWriter:
    HEADER = ["timestamp", "modulo", "tag", "alvo", "lido", "erro", "extra"]

    def __init__(self, path, module):
        self.module = module
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(self.HEADER)

    def row(self, tag, alvo=None, lido=None, erro=None, extra=None):
        def enc(v):
            if v is None:
                return ""
            if isinstance(v, (list, tuple, np.ndarray)):
                return jdump([round(float(a), 6) for a in v])
            if isinstance(v, (float, np.floating)):
                return "%.6f" % v
            return str(v)
        self.w.writerow([datetime.datetime.now().isoformat(timespec="milliseconds"),
                         self.module, tag, enc(alvo), enc(lido), enc(erro),
                         jdump(extra) if extra is not None else ""])
        self.f.flush()

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass


class RunLog:
    def __init__(self, base, sim):
        self.base = base
        self.suffix = "_sim" if sim else ""
        os.makedirs(base, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = os.path.join(base, stamp + self.suffix)
        os.makedirs(self.dir, exist_ok=True)
        self.writers = []

    def prev_dirs(self):
        """Runs anteriores do mesmo tipo (real ou sim), mais novo primeiro."""
        out = []
        for name in sorted(os.listdir(self.base), reverse=True):
            p = os.path.join(self.base, name)
            if not os.path.isdir(p) or p == self.dir:
                continue
            if name.endswith("_sim") != (self.suffix == "_sim"):
                continue
            out.append(p)
        return out

    def csv(self, module, name=None):
        w = CsvWriter(os.path.join(self.dir, (name or module) + ".csv"), module)
        self.writers.append(w)
        return w

    def save_summary(self, module, data):
        with open(os.path.join(self.dir, "summary_%s.json" % module), "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, default=_json_default)

    def find_file(self, fname):
        """Arquivo do run atual; se nao existir, do run anterior mais novo."""
        p = os.path.join(self.dir, fname)
        if os.path.exists(p):
            return p
        for d in self.prev_dirs():
            p = os.path.join(d, fname)
            if os.path.exists(p):
                return p
        return None

    def load_summary(self, module):
        p = self.find_file("summary_%s.json" % module)
        if p is None:
            return None
        with open(p, encoding="utf-8") as f:
            return json.load(f)

    def close(self):
        for w in self.writers:
            w.close()


# ----------------------------------------------------------------------------
# Hardware status normalizado + avaliacao
# ----------------------------------------------------------------------------
_NO_ERROR = (0, "0", "", None, False, "None", "none", "False", "[]")


def _is_err(v):
    if isinstance(v, (list, tuple)):
        return any(_is_err(a) for a in v)
    if isinstance(v, str):
        # o servidor do Ned devolve "''" (string com duas aspas) quando nao ha mensagem
        v = v.strip().strip("'\"").strip()
    return v not in _NO_ERROR


def evaluate_hw(cfg, hs):
    """Devolve lista de (nivel, texto). Niveis: ABORT, SOFT (pode seguir se Felipe aceitar),
    CALIB (precisa de C1), WARN."""
    out = []
    if not hs["connection_up"]:
        out.append(("ABORT", "connection_up = False"))
    if hs["calibration_in_progress"]:
        out.append(("ABORT", "calibracao em andamento"))
    if hs["calibration_needed"]:
        out.append(("CALIB", "calibration_needed = True (rode o C1)"))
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
# RobotIO: unica camada que fala com a PyNiryo (ou com o robo falso)
# ----------------------------------------------------------------------------
class RobotIO:
    def __init__(self, cfg, connect_fn, sim=False):
        self.cfg = cfg
        self.connect_fn = connect_fn
        self.sim = sim
        self.r = connect_fn()
        self.moves = 0
        self.ik_ok = None
        self.hook = None                   # chamado a cada hw_check_every_moves movimentos
        self._warned_read = set()

    # --- toda chamada ao robo passa por aqui: se nao responder, avisa qual comando esta esperando ---
    HANG_HINT = ("Se NAO e um movimento longo, verifique: (1) outro programa/janela ainda conectado ao robo "
                 "(PowerShell: Get-Process python); (2) ping -t do cabo; (3) o robo travou e precisa reiniciar. "
                 "Se Ctrl+C nao reagir, feche a janela do PowerShell.")

    def _c(self, name, *args):
        fn = getattr(self.r, name)
        if self.sim:
            return fn(*args)
        limit = self.cfg.watch_move_s if (name.startswith("move") or name == "calibrate_auto") else self.cfg.watch_s
        done = threading.Event()

        def watch():
            waited = 0.0
            while not done.wait(limit):
                waited += limit
                print("\nAGUARDANDO O ROBO ha %.0f s no comando %s ..." % (waited, name))
                if waited == limit:
                    print(self.HANG_HINT)

        threading.Thread(target=watch, daemon=True).start()
        try:
            return fn(*args)
        finally:
            done.set()

    # --- tempo (no --sim o relogio e virtual: nada dorme de verdade) ---
    def now(self):
        return self.r.clock() if self.sim else time.monotonic()

    def sleep(self, s):
        if s <= 0:
            return
        if self.sim:
            self.r.advance(s)
        else:
            time.sleep(s)

    # --- seguranca ---
    def checkpoint(self):
        if msvcrt is not None:
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("p", "P", "\x1b"):
                    raise PanicStop()

    def joint_in_limits(self, j, v):
        lo, hi = self.cfg.joint_limits[j]
        return lo - self.cfg.joint_tol <= v <= hi + self.cfg.joint_tol

    def check_joints(self, q, allow_home=False):
        if allow_home and all(abs(a - b) < 1e-9 for a, b in zip(q, self.cfg.home)):
            return
        for j in range(6):
            if abs(q[j] - self.cfg.home[j]) < 1e-9:
                continue     # valor exato da HOME e aceito (a HOME dos testes tem J3 = -1.25, fora da tabela)
            if not self.joint_in_limits(j, q[j]):
                lo, hi = self.cfg.joint_limits[j]
                raise SafetyError("alvo J%d = %.4f fora do limite [%.2f, %.2f]" % (j + 1, q[j], lo, hi))

    def check_pose(self, p):
        c = self.cfg
        x, y, z = p[0], p[1], p[2]
        if not (c.box_x[0] <= x <= c.box_x[1] and c.box_y[0] <= y <= c.box_y[1]
                and c.box_z[0] <= z <= c.box_z[1]):
            raise SafetyError("alvo (%.4f, %.4f, %.4f) fora da caixa x%s y%s z%s" %
                              (x, y, z, c.box_x, c.box_y, c.box_z))
        if z < c.z_min_safe:
            raise SafetyError("z %.4f abaixo do z minimo %.3f" % (z, c.z_min_safe))
        if self.ik_ok:
            try:
                q = self._c("inverse_kinematics", [float(a) for a in p])
            except Exception as e:
                raise SafetyError("IK nao resolveu o alvo %s (%s)" % (r4(p), e))
            self.check_joints([float(a) for a in q])

    def _pre_move(self):
        self.checkpoint()
        if self.hook is not None and self.moves > 0 and self.moves % self.cfg.hw_check_every_moves == 0:
            self.hook()

    # --- movimento ---
    def set_speed(self, pct):
        self._c("set_arm_max_velocity", int(pct))

    def move_joints(self, q, allow_home=False):
        q = [float(a) for a in q]
        self.check_joints(q, allow_home)
        self._pre_move()
        self._c("move_joints", q)
        self.moves += 1

    def move_pose(self, p):
        p = [float(a) for a in p]
        self.check_pose(p)
        self._pre_move()
        self._c("move_pose", p)
        self.moves += 1

    def fixed_pose(self, x, y, z):
        c = self.cfg
        return [x, y, z, c.roll, c.pitch, c.yaw]

    # --- leitura (toda leitura passa por aqui, com espera configuravel) ---
    def read_joints(self, settle=True, wait=None):
        self.sleep(self.cfg.settle_s if wait is None and settle else (wait or 0.0))
        q = [float(a) for a in self._c("get_joints", )]
        for j in range(6):
            lo, hi = self.cfg.joint_limits[j]
            m = self.cfg.joint_read_margin
            near_known = (max(abs(a - b) for a, b in zip(q, self.cfg.rest_ref)) < 0.05 or
                          max(abs(a - b) for a, b in zip(q, self.cfg.home)) < 0.05)
            if (q[j] < lo - m or q[j] > hi + m) and j not in self._warned_read and not near_known:
                self._warned_read.add(j)
                print("AVISO: J%d lida = %.4f fora de [%.2f, %.2f] (+margem). Confira a tabela de limites." %
                      (j + 1, q[j], lo, hi))
        return q

    def read_pose(self, settle=True, wait=None):
        self.sleep(self.cfg.settle_s if wait is None and settle else (wait or 0.0))
        return [float(a) for a in self._c("get_pose", ).to_list()]

    def read_joints_timed(self):
        if self.sim:
            t0 = self.r.clock()
            q = [float(a) for a in self._c("get_joints", )]
            return q, self.r.clock() - t0
        t0 = time.perf_counter()
        q = [float(a) for a in self._c("get_joints", )]
        return q, time.perf_counter() - t0

    # --- hardware / ferramenta / calibracao ---
    def hw_status(self):
        h = self._c("get_hardware_status", )
        return dict(
            rpi_temp=float(h.rpi_temperature),
            hardware_version=h.hardware_version,
            connection_up=bool(h.connection_up),
            error_message=h.error_message,
            calibration_needed=bool(h.calibration_needed),
            calibration_in_progress=bool(h.calibration_in_progress),
            motor_names=list(h.motor_names),
            motor_types=list(h.motor_types),
            motor_temps=[float(a) for a in h.motors_temperature],
            motor_volts=[float(a) for a in h.motors_voltage],
            hw_errors=list(h.hardware_errors),
        )

    def update_tool(self):
        self._c("update_tool", )

    def tool_name(self):
        t = self._c("get_current_tool_id", )
        return getattr(t, "name", str(t))

    def calibrate_auto(self):
        self._c("calibrate_auto", )

    def probe_ik(self):
        """Testa se inverse_kinematics responde no servidor do robo (software 3.1.1)."""
        try:
            q = [float(a) for a in self._c("get_joints", )]
            p = [float(a) for a in self._c("get_pose", ).to_list()]
            qi = [float(a) for a in self._c("inverse_kinematics", p)]
            diff = max(abs(a - b) for a, b in zip(q, qi))
            self.ik_ok = True
            return True, diff
        except Exception as e:
            self.ik_ok = False
            return False, str(e)

    def learning_mode(self, enabled, confirmed=False):
        if enabled and not confirmed:
            q = self.read_joints(settle=False)
            d = max(abs(a - b) for a, b in zip(q, self.cfg.home))
            if d > 0.3:
                raise SafetyError("braco a %.2f rad da HOME: confirme antes de ativar learning mode "
                                  "(o braco pode cair)" % d)
        self._c("set_learning_mode", bool(enabled))

    # --- panico ---
    def panic(self):
        print("\n*** PARADA: encerrando a conexao e tentando subir para z seguro ***")
        print("(a PyNiryo 1.0.5 nao tem funcao de stop: o movimento em curso termina antes)")
        try:
            self.r.close_connection()
        except Exception:
            pass
        try:
            self.r = self.connect_fn()
            p = [float(a) for a in self._c("get_pose", ).to_list()]
            c = self.cfg
            if c.box_x[0] <= p[0] <= c.box_x[1] and c.box_y[0] <= p[1] <= c.box_y[1]:
                z = min(max(p[2], c.z_travel), c.box_z[1]) if p[2] <= c.box_z[1] else p[2]
                self._c("move_pose", [p[0], p[1], z, c.roll, c.pitch, c.yaw])
                print("Subiu para z = %.3f m" % z)
            else:
                print("Fora da caixa em xy: nao subo sozinho. Mova o braco manualmente.")
        except Exception as e:
            print("Nao consegui subir sozinho (%s). Mova o braco manualmente." % e)

    def close(self):
        try:
            self.r.close_connection()
        except Exception:
            pass


# ----------------------------------------------------------------------------
# Contexto da suite (config, io, log, perguntas, checagem de seguranca)
# ----------------------------------------------------------------------------
class Ctx:
    def __init__(self, cfg, io, log, args):
        self.cfg, self.io, self.log, self.args = cfg, io, log, args
        self.results = {}
        self.accepted_soft = set()
        self.auto = False
        self.t_start = time.time()
        self.console_path = None
        io.hook = lambda: self.safety_check("hook", light=True)

    def confirm_step(self, msg):
        """Enter executa, p pula, q sai. Com --yes executa sempre."""
        print("\n" + msg)
        if self.args.yes:
            return True
        r = input("Enter = executar, p = pular, q = sair: ").strip().lower()
        if r == "q":
            raise QuitSuite()
        return r != "p"

    def ask(self, prompt, default=""):
        if self.args.yes:
            return default
        r = input(prompt).strip()
        return r if r else default

    def safety_check(self, module, allow_calib=False, light=False):
        hs = self.io.hw_status()
        issues = evaluate_hw(self.cfg, hs)
        for lvl, txt in issues:
            if not light or lvl in ("ABORT", "SOFT"):
                print("  [%s] %s" % (lvl, txt))
        if any(l == "ABORT" for l, _ in issues):
            raise SafetyError("hardware: " + "; ".join(t for l, t in issues if l == "ABORT"))
        for lvl, txt in issues:
            if lvl == "SOFT" and txt not in self.accepted_soft:
                if self.args.yes:
                    raise SafetyError("erro de hardware sem aceite manual: " + txt)
                r = input("  Erro reportado (%s). Continuar mesmo assim? (s/N): " % txt).strip().lower()
                if r != "s":
                    raise SafetyError("erro de hardware nao aceito: " + txt)
                self.accepted_soft.add(txt)
        if not allow_calib and any(l == "CALIB" for l, _ in issues):
            raise SafetyError("calibration_needed = True: rode o C1 antes de mover")
        return hs


# ----------------------------------------------------------------------------
# Robo falso (--sim). SO PARA TESTAR A LOGICA: a geometria abaixo e aproximada e NAO e
# a do Ned. Os erros injetados imitam o que foi medido (J4/J5 passam do alvo, J6 fica
# abaixo, steppers quase perfeitos, assentamento exponencial, folga por junta).
# ----------------------------------------------------------------------------
class SimKin:
    D1, L2, L3, L4 = 0.17, 0.221, 0.28, 0.12     # APROXIMADO (m), escolhido so para a caixa caber nos limites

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


class _SimTool:
    name = "GRIPPER_1"


class SimNiryo:
    # verdade-terreno injetada (impressa no fim do C2 em --sim para comparar com a estimativa)
    OVER = np.array([0.0, 0.0, 0.0, 0.0105, 0.0095, -0.0080])     # passa (+) / fica abaixo (-) do alvo
    BACK = np.array([0.0010, 0.0008, 0.0010, 0.0015, 0.0015, 0.0020])
    GAIN = np.array([0.0, 0.0, 0.0, 0.0040, 0.0030, -0.0030])
    OFFS = np.array([0.0, 0.0, 0.0, 0.0010, -0.0020, 0.0010])
    NOISE = np.array([0.0003, 0.0003, 0.0003, 0.0015, 0.0015, 0.0015])
    TAU = 0.12
    KAPPA = 0.015
    HOME = np.array([0.0, 0.5, -1.25, 0.0, 0.0, 0.0])

    def __init__(self, seed=1, fault=None):
        self.rng = np.random.default_rng(seed)
        self.fault = fault
        self.t = 0.0
        rest = np.array([0.007, 0.599, -1.336, 0.0, 0.0, -0.010])
        self.cmd = rest.copy()
        self.final = rest.copy()
        self.gap = np.zeros(6)
        self.t_end = 0.0
        self.sign = np.ones(6)
        self.speed = 100
        self.n_moves = 0
        self.calibrated = fault != "calib"
        self.cal_until = None
        self.learning = False

    def truth_folga(self):
        return 2 * (self.OVER - self.BACK / 2)

    # relogio virtual
    def clock(self):
        return self.t

    def advance(self, s):
        self.t += s

    def _lat(self):
        self.t += float(self.rng.uniform(0.015, 0.035))

    def _actual_now(self):
        return self.final + self.gap * math.exp(-(self.t - self.t_end) / self.TAU)

    def _move(self, qcmd):
        if self.cal_until is not None and self.t < self.cal_until:
            raise RuntimeError("calibracao em andamento")
        if not self.calibrated:
            raise RuntimeError("robo nao calibrado")
        qcmd = np.array(qcmd, dtype=float)
        d = qcmd - self.cmd
        s = np.where(np.abs(d) > 1e-9, np.sign(d), self.sign)
        self.sign = s
        err = (self.OFFS + self.GAIN * (qcmd - self.HOME) + s * (self.OVER - self.BACK / 2)
               + self.rng.normal(0.0, 1.0, 6) * self.NOISE)
        self.final = qcmd + err
        self.gap = -d * self.KAPPA
        dur = float(np.max(np.abs(d))) / (1.2 * self.speed / 100.0) + 0.2
        self.t += dur
        self.t_end = self.t
        self.cmd = qcmd
        self.n_moves += 1

    # --- API espelhando NiryoRobot ---
    def set_arm_max_velocity(self, pct):
        self.speed = max(1, min(100, int(pct)))

    def set_learning_mode(self, enabled):
        self.learning = bool(enabled)

    def move_joints(self, q):
        self._move(q)

    def move_pose(self, p):
        self._move(SimKin.ik([float(a) for a in p]))

    move_linear_pose = move_pose

    def get_joints(self):
        self._lat()
        return list(self._actual_now() + self.rng.normal(0.0, 5e-5, 6))

    def get_pose(self):
        self._lat()
        return _PoseObj(SimKin.fk(list(self._actual_now())))

    def inverse_kinematics(self, p):
        try:
            return SimKin.ik([float(a) for a in p])
        except ValueError as e:
            raise RuntimeError(str(e))

    def forward_kinematics(self, q):
        return _PoseObj(SimKin.fk(list(q)))

    def update_tool(self):
        pass

    def get_current_tool_id(self):
        return _SimTool()

    def need_calibration(self):
        return not self.calibrated

    def calibrate_auto(self):
        if not self.calibrated:
            self.cal_until = self.t + 6.0

    def get_hardware_status(self):
        self._lat()
        if self.cal_until is not None and self.t >= self.cal_until:
            self.calibrated = True
            self.cal_until = None
        h = _SimHW()
        warm = 3.0 * (1 - math.exp(-self.t / 900.0))
        h.rpi_temperature = 48.0 + warm
        h.hardware_version = "ned1"
        h.connection_up = True
        h.error_message = ""
        h.calibration_needed = not self.calibrated
        h.calibration_in_progress = self.cal_until is not None and self.t < self.cal_until
        h.motor_names = ["Stepper 1", "Stepper 2", "Stepper 3", "XL-430 4", "XL-430 5", "XL-320 6"]
        h.motor_types = ["Niryo Stepper"] * 3 + ["XL-430", "XL-430", "XL-320"]
        h.motors_temperature = [34.0 + warm + 0.002 * self.n_moves * (j + 1) / 6 for j in range(6)]
        h.motors_voltage = [12.0] * 6
        h.hardware_errors = [0] * 6
        if self.fault == "temp":
            h.motors_temperature[2] = 70.0
        if self.fault == "error":
            h.hardware_errors[3] = 32
        return h

    def close_connection(self):
        pass


# ----------------------------------------------------------------------------
# C0 - Pre-checagem
# ----------------------------------------------------------------------------
def mod_c0(ctx):
    io, cfg = ctx.io, ctx.cfg
    banner("C0 - PRE-CHECAGEM (nao move o robo)")
    out = {"module": "C0", "ok": False}
    hs = io.hw_status()
    print_hw(hs)
    issues = evaluate_hw(cfg, hs)
    for lvl, txt in issues:
        print("  [%s] %s" % (lvl, txt))
    out["hw"] = hs
    out["issues"] = issues

    try:
        io.update_tool()
        tool = io.tool_name()
    except Exception as e:
        tool = "ERRO: %s" % e
    print("Ferramenta detectada: %s" % tool)
    out["tool"] = tool
    if tool != "GRIPPER_1":
        print("  AVISO: esperado GRIPPER_1 (XL-320). CONFIRMAR a ferramenta antes dos modulos com caneta.")

    lat = []
    for _ in range(cfg.latency_n):
        _, dt = io.read_joints_timed()
        lat.append(dt)
    lat = np.array(lat)
    out["latency_s"] = dict(mean=float(lat.mean()), p95=float(np.percentile(lat, 95)), max=float(lat.max()))
    print("Latencia de get_joints (%d leituras): media %.1f ms, p95 %.1f ms, max %.1f ms" %
          (len(lat), lat.mean() * 1e3, np.percentile(lat, 95) * 1e3, lat.max() * 1e3))
    if lat.max() > 0.25:
        print("  AVISO: latencia alta. Confira o ping -t do cabo Ethernet.")

    q = io.read_joints(settle=False)
    p = io.read_pose(settle=False)
    out["joints"], out["pose"] = q, p
    print("Juntas atuais (rad):", r4(q))
    print("Pose atual (m, rad):", r4(p))
    print("Orientacao fixa de desenho no CONFIG: roll %.3f pitch %.3f yaw %.3f (CONFIRMAR comparando com a pose acima "
          "quando o punho estiver na orientacao de desenho)" % (cfg.roll, cfg.pitch, cfg.yaw))

    ok, info = io.probe_ik()
    out["ik_ok"] = ok
    if ok:
        print("inverse_kinematics responde (diferenca max para as juntas lidas: %.4f rad). "
              "Alvos cartesianos serao checados contra os limites de junta." % info)
    else:
        print("AVISO: inverse_kinematics indisponivel (%s). Alvos cartesianos serao checados so contra "
              "caixa e z minimo; juntas lidas serao conferidas depois do movimento." % info)

    out["ok"] = not any(l == "ABORT" for l, _ in issues)
    if not out["ok"]:
        print("\nC0: ABORTAR. Resolva os itens ABORT acima antes de continuar.")
    else:
        print("\nC0: sem item ABORT.")
    return out


# ----------------------------------------------------------------------------
# C1 - Calibracao de motores
# ----------------------------------------------------------------------------
SSH_CMDS = (
    "  ssh -o ServerAliveInterval=15 niryo@169.254.200.200\n"
    "  rosservice call /niryo_robot/joints_interface/request_new_calibration\n"
    "  rosservice call /niryo_robot/joints_interface/calibrate_motors \"value: 1\"\n"
    "  (CONFIRMAR a sintaxe: os nomes dos servicos vem do exec-py.md; o 1o servico pode pedir argumentos)\n"
    "  Status 1 = calibracao concluida.")


def _wait_calibration(ctx, timeout):
    io = ctx.io
    t0 = io.now()
    while io.now() - t0 < timeout:
        hs = io.hw_status()
        if not hs["calibration_in_progress"] and not hs["calibration_needed"]:
            return True
        io.sleep(1.0)
    return False


def mod_c1(ctx):
    io, cfg = ctx.io, ctx.cfg
    banner("C1 - CALIBRACAO DE MOTORES")
    out = {"module": "C1"}
    hs = io.hw_status()
    out["calibration_needed_before"] = hs["calibration_needed"]
    print("calibration_needed = %s | calibration_in_progress = %s" %
          (hs["calibration_needed"], hs["calibration_in_progress"]))

    if hs["calibration_needed"]:
        if not ctx.confirm_step("O robo precisa de calibracao. Rodar calibrate_auto (o braco se move; area livre, "
                                "sem caneta)?"):
            out["skipped"] = True
            return out
        io.calibrate_auto()
        done = _wait_calibration(ctx, cfg.calib_timeout_s)
        print("Calibracao concluida." if done else "TEMPO ESGOTADO esperando a calibracao.")
    else:
        print("Motores ja calibrados: calibrate_auto nao faria nada (documentacao da PyNiryo).")
        if not ctx.args.yes:
            r = input("Forcar NOVA calibracao via ROS/SSH? (s/N): ").strip().lower()
            if r == "s":
                print("Rode estes comandos em outro terminal e volte aqui:\n" + SSH_CMDS)
                input("Enter quando terminar: ")
                _wait_calibration(ctx, cfg.calib_timeout_s)

    hs = io.hw_status()
    out["calibration_needed_after"] = hs["calibration_needed"]
    out["ok"] = not hs["calibration_needed"] and not hs["calibration_in_progress"]
    print("Depois: calibration_needed = %s" % hs["calibration_needed"])

    q = io.read_joints(settle=False)
    p = io.read_pose(settle=False)
    out["rest_joints"], out["rest_pose"] = q, p
    diff = [a - b for a, b in zip(q, cfg.rest_ref)]
    out["rest_diff_vs_ref"] = diff
    print("Pose de repouso registrada (juntas, rad):", r4(q))
    print("Referencia medida antes              :", r4(cfg.rest_ref))
    print("Diferenca                            :", r4(diff))
    if max(abs(d) for d in diff) > cfg.rest_tol_rad:
        print("  AVISO: diferenca > %.3f rad. Se o braco nao estava deitado no repouso, ignore; senao "
              "a calibracao mudou." % cfg.rest_tol_rad)
    return out


# ----------------------------------------------------------------------------
# Z0 - Juntas para 0 rad (posicao de partida limpa antes da bateria de testes)
# ----------------------------------------------------------------------------
def mod_z0(ctx):
    io, cfg = ctx.io, ctx.cfg
    banner("Z0 - LEVAR AS 6 JUNTAS PARA 0 RAD")
    out = {"module": "Z0"}
    ctx.safety_check("Z0")
    zero = [0.0] * 6
    io.check_joints(zero)            # SafetyError se 0 estiver fora da tabela de limites
    q = io.read_joints(settle=False)
    print("Juntas atuais (rad):", r4(q))
    print("Alvo               :", zero, "(maior deslocamento: %.3f rad)" % max(abs(a) for a in q))
    if not ctx.confirm_step("O braco vai para [0, 0, 0, 0, 0, 0] em espaco de juntas, na velocidade %d%%. "
                            "Area livre, SEM caneta, e confira o espaco ACIMA e A FRENTE do braco "
                            "(a altura dessa pose nao foi medida)." % cfg.speed_pct):
        out["skipped_run"] = True
        return out
    csvw = ctx.log.csv("Z0")
    io.set_speed(cfg.speed_pct)
    io.move_joints(zero)
    q = io.read_joints()
    err = [a - b for a, b in zip(q, zero)]
    p = io.read_pose(settle=False)
    csvw.row("zero", alvo=zero, lido=q, erro=err, extra=dict(pose=p))
    print("Juntas lidas (rad):", r4(q))
    print("Erro vs 0         :", r4(err), "| max %.4f rad" % max(abs(e) for e in err))
    print("Pose na posicao zero (m, rad):", r4(p))
    out["joints"], out["err"], out["pose"] = q, err, p
    out["ok"] = True
    return out


# ----------------------------------------------------------------------------
# C2 - Juntas
# ----------------------------------------------------------------------------
def _c2_plan(ctx, joints):
    cfg, io = ctx.cfg, ctx.io
    plan = []   # (j, d, senses_validos)
    skipped = []
    for j in joints:
        for a in cfg.c2_amps:
            for sgn in (+1, -1):
                d = sgn * a
                T = cfg.home[j] + d
                if not io.joint_in_limits(j, T):
                    skipped.append("J%d %+.2f (alvo %.3f fora do limite)" % (j + 1, d, T))
                    continue
                senses = [0]
                for sense in (+1, -1):
                    P = T - sense * cfg.c2_prepoint_rad
                    if io.joint_in_limits(j, P):
                        senses.append(sense)
                    else:
                        skipped.append("J%d %+.2f chegando com sentido %+d (pre-ponto %.3f fora do limite)" %
                                       (j + 1, d, sense, P))
                plan.append((j, d, senses))
    return plan, skipped


def analyze_joint(cfg, samples, j):
    """samples: lista de dict(d, sense, e). Devolve estatisticas da junta."""
    d = np.array([s["d"] for s in samples])
    e = np.array([s["e"] for s in samples])
    sense = np.array([s["sense"] for s in samples])
    res = {"n": int(e.size)}
    res["max_abs_err"] = float(np.abs(e).max())
    res["rms_err"] = float(np.sqrt(np.mean(e ** 2)))
    use = sense != 0
    if use.sum() >= 4 and np.unique(sense[use]).size == 2 and np.unique(d[use]).size >= 2:
        # e = offset + ganho*d + c*sentido, so com chegadas por + e por - (o sentido nao se confunde com o ganho)
        A = np.column_stack([np.ones(int(use.sum())), d[use], sense[use]])
        offset, gain, c = np.linalg.lstsq(A, e[use], rcond=None)[0]
        res["fit"] = "offset+ganho+sentido (chegadas por + e por -)"
        res["folga_fit"] = float(2 * c)
    elif np.unique(d).size >= 2:
        gain, offset = np.polyfit(d, e, 1)
        res["fit"] = "so offset+ganho; ganho pode estar misturado com o sentido (faltou chegar por + e por -)"
        res["folga_fit"] = None
    else:
        gain, offset = 0.0, float(e.mean())
        res["fit"] = "um unico alvo: so offset"
        res["folga_fit"] = None
    res["gain"], res["offset"] = float(gain), float(offset)
    resid = e - (offset + gain * d)
    res["rms_after_fit"] = float(np.sqrt(np.mean(resid ** 2)))
    by = {}
    for sv, name in ((0, "direto"), (+1, "chega_mais"), (-1, "chega_menos")):
        m = sense == sv
        by[name] = float(e[m].mean()) if m.any() else None
    res["mean_err_by_sense"] = by
    res["folga"] = (by["chega_mais"] - by["chega_menos"]) if by["chega_mais"] is not None and by["chega_menos"] is not None else None
    # dispersao: desvio padrao dentro de cada grupo (d, sense) com >=2 repeticoes, agrupado
    var = []
    for dv in np.unique(d):
        for sv in (0, 1, -1):
            m = (d == dv) & (sense == sv)
            if m.sum() >= 2:
                var.append(np.var(e[m], ddof=1))
    res["dispersao"] = float(np.sqrt(np.mean(var))) if var else None
    # recomendacao
    if j < 3:
        res["rec"] = "steppers: nao compensar (erro baixo e sem sistematico relevante)" if res["max_abs_err"] < cfg.comp_min_rad \
            else "steppers com erro %.4f rad: investigar antes de compensar" % res["max_abs_err"]
        res["compensar"] = False
    else:
        gain_frac = 1.0 - res["rms_after_fit"] / res["rms_err"] if res["rms_err"] > 0 else 0.0
        res["fit_reduz_frac"] = float(gain_frac)
        if res["max_abs_err"] < cfg.comp_min_rad:
            res["rec"] = "erro abaixo de %.4f rad: nao precisa compensar" % cfg.comp_min_rad
            res["compensar"] = False
        elif gain_frac >= cfg.comp_gain_frac:
            res["rec"] = "compensar offset+ganho em software (o ajuste reduz o RMS em %.0f%%)" % (100 * gain_frac)
            res["compensar"] = True
        elif res["folga"] is not None and abs(res["folga"]) >= cfg.comp_min_rad:
            res["rec"] = ("erro depende do sentido de chegada (folga %.4f rad): offset+ganho nao resolvem; "
                          "chegar sempre pelo mesmo sentido" % res["folga"])
            res["compensar"] = False
        else:
            res["rec"] = "erro sem padrao simples (offset/ganho/sentido): nao compensar"
            res["compensar"] = False
    return res


def mod_c2(ctx):
    io, cfg = ctx.io, ctx.cfg
    banner("C2 - JUNTAS (cada junta isolada a partir da HOME)")
    out = {"module": "C2"}
    ctx.safety_check("C2")
    while True:
        sel = ctx.ask("Juntas a testar (numeros de 1 a 6 separados por virgula, ex. 1,2,3; Enter = todas): ", "")
        try:
            joints = [int(s) - 1 for s in sel.replace(" ", "").split(",") if s] if sel else list(range(6))
            if joints and all(0 <= j < 6 for j in joints):
                break
        except ValueError:
            pass
        print("Entrada invalida. Digite so numeros de 1 a 6 separados por virgula (ex. 1,2,3) ou Enter para todas.")
    plan, skipped = _c2_plan(ctx, joints)
    n_moves = sum(len(sn) * cfg.c2_n * 2 for _, _, sn in plan)
    print("Juntas: %s | alvos: %d | repeticoes: %d | ~%d movimentos (tempo real: medido ao fim)" %
          (["J%d" % (j + 1) for j in joints], len(plan), cfg.c2_n, n_moves))
    print("HOME:", cfg.home, "| pre-ponto de %.2f rad para chegar por cada sentido" % cfg.c2_prepoint_rad)
    for s in skipped:
        print("  PULADO:", s)
    out["skipped_targets"] = skipped
    if not ctx.confirm_step("Area livre, SEM caneta na garra, ping estavel. O braco vai para a HOME e depois "
                            "movera uma junta por vez."):
        out["skipped_run"] = True
        return out

    t_start = io.now()
    csvw = ctx.log.csv("C2")
    io.set_speed(cfg.speed_pct)
    io.move_joints(cfg.home, allow_home=True)
    samples = {j: [] for j in joints}
    max_other = 0.0
    for j in joints:
        for (jj, d, senses) in [p for p in plan if p[0] == j]:
            T = list(cfg.home)
            T[j] += d
            for sense in senses:
                for rep in range(cfg.c2_n):
                    if sense == 0:
                        io.move_joints(cfg.home, allow_home=True)
                    else:
                        P = list(cfg.home)
                        P[j] = T[j] - sense * cfg.c2_prepoint_rad
                        io.move_joints(P)
                    io.move_joints(T)
                    q = io.read_joints()
                    e = q[j] - T[j]
                    other = max(abs(q[k] - cfg.home[k]) for k in range(6) if k != j)
                    max_other = max(max_other, other)
                    samples[j].append(dict(d=d, sense=sense, e=e))
                    csvw.row("J%d d=%+.2f sentido=%+d rep=%d" % (j + 1, d, sense, rep + 1),
                             alvo=T, lido=q, erro=e, extra=dict(j=j + 1, d=d, sense=sense, rep=rep + 1))
        io.move_joints(cfg.home, allow_home=True)

    out["max_other_joint_move_rad"] = max_other
    out["joints"] = {}
    rows = []
    for j in joints:
        res = analyze_joint(cfg, samples[j], j)
        out["joints"]["J%d" % (j + 1)] = res
        by = res["mean_err_by_sense"]
        f = lambda v: "   -   " if v is None else "%+.4f" % v
        rows.append(("J%d" % (j + 1), res["n"], "%+.4f" % res["offset"], "%+.4f" % res["gain"],
                     f(res["folga"]), f(res["dispersao"]), "%.4f" % res["max_abs_err"],
                     f(by["direto"]), f(by["chega_mais"]), f(by["chega_menos"])))
    print("\nResultado por junta (erros em rad = lido - alvo; ganho adimensional):")
    print_table(["junta", "n", "offset", "ganho", "folga", "dispers.", "max|e|", "direto", "chega+", "chega-"], rows)
    print("folga = erro medio chegando por + menos erro medio chegando por - (inclui o 'passar do alvo').")
    print("Maior movimento das outras juntas: %.4f rad" % max_other)
    for j in joints:
        res = out["joints"]["J%d" % (j + 1)]
        print("  J%d: %s" % (j + 1, res["rec"]))
    comp = {}
    for j in joints:
        res = out["joints"]["J%d" % (j + 1)]
        if j >= 3 and res.get("compensar"):
            comp["J%d" % (j + 1)] = dict(offset=res["offset"], gain=res["gain"], ref_home=cfg.home[j])
    out["joint_comp"] = comp
    out["elapsed_s"] = io.now() - t_start
    out["moves"] = n_moves
    print("Tempo medido do modulo: %.1f min (%d movimentos)" % (out["elapsed_s"] / 60.0, n_moves))
    out["ok"] = True
    if io.sim:
        tf = io.r.truth_folga()
        print("\n[--sim] verdade injetada: offset", r4(io.r.OFFS), "ganho", r4(io.r.GAIN), "folga", r4(tf))
    return out


# ----------------------------------------------------------------------------
# C3 - Tempo de assentamento
# ----------------------------------------------------------------------------
def settle_time(ts, devj, devp, tol_rad, tol_mm):
    """Menor t a partir do qual todas as amostras ficam dentro das tolerancias (None se nunca)."""
    ok = [(dj <= tol_rad and dp <= tol_mm) for dj, dp in zip(devj, devp)]
    if not ok or not ok[-1]:
        return None
    k = len(ok) - 1
    while k > 0 and ok[k - 1]:
        k -= 1
    return ts[k]


def _c3_moves(ctx):
    cfg, io = ctx.cfg, ctx.io
    h = np.array(cfg.home)
    mv = []
    for j, d, name in ((0, +0.3, "J1 +0.3 rad"), (1, -0.3, "J2 -0.3 rad"), (3, +0.3, "J4 +0.3 rad"),
                       (4, +0.3, "J5 +0.3 rad")):
        a = h.copy()
        b = h.copy()
        b[j] += d
        mv.append((name, "joints", list(a), list(b)))
    xm = 0.5 * (cfg.box_x[0] + cfg.box_x[1])
    ym = 0.5 * (cfg.box_y[0] + cfg.box_y[1])
    z = cfg.c4_z
    P = io.fixed_pose
    mv.append(("cart 3 cm em +x", "pose", P(xm, ym, z), P(xm + 0.03, ym, z)))
    mv.append(("cart 8 cm diagonal", "pose", P(xm - 0.04, ym - 0.04, z), P(xm + 0.04, ym + 0.04, z)))
    mv.append(("cart descida 5 cm em z", "pose", P(xm, ym, z + 0.04), P(xm, ym, z - 0.01)))
    return mv


def mod_c3(ctx):
    io, cfg = ctx.io, ctx.cfg
    banner("C3 - TEMPO DE ASSENTAMENTO")
    out = {"module": "C3"}
    ctx.safety_check("C3")
    moves = _c3_moves(ctx)
    print("%d tipos de movimento x %d repeticoes. Leitura de juntas e pose a cada %.2f s ate %.1f s." %
          (len(moves), cfg.c3_n, cfg.c3_dt, cfg.c3_window))
    print("Tolerancia de 'estavel': %.2f mm na pose e %.4f rad nas juntas (CONFIRMAR)." %
          (cfg.c3_tol_mm, cfg.c3_tol_rad))
    if not ctx.confirm_step("Area livre, SEM caneta. O braco vai executar os movimentos tipicos."):
        out["skipped_run"] = True
        return out
    csvw = ctx.log.csv("C3")
    io.set_speed(cfg.speed_pct)
    io.move_joints(cfg.home, allow_home=True)
    summary = []
    all_settle = []
    worst_dev05_mm, worst_dev05_rad = 0.0, 0.0
    for name, kind, a, b in moves:
        settles, dev05_mm, dev05_rad, unstable = [], [], [], 0
        for rep in range(cfg.c3_n):
            if kind == "joints":
                io.move_joints(a, allow_home=True)
            else:
                io.move_pose(a)
            io.sleep(cfg.c3_window)                    # parte do repouso total
            if kind == "joints":
                io.move_joints(b)
            else:
                io.move_pose(b)
            t0 = io.now()
            ts, qs, ps = [], [], []
            while True:
                t_loop = io.now()
                if t_loop - t0 > cfg.c3_window:
                    break
                q, _ = io.read_joints_timed()
                p = io.read_pose(settle=False)
                ts.append(io.now() - t0)
                qs.append(q)
                ps.append(p)
                spent = io.now() - t_loop
                io.sleep(max(0.0, cfg.c3_dt - spent))
            ts = np.array(ts)
            qs, ps = np.array(qs), np.array(ps)
            tail = ts >= (cfg.c3_window - 0.3)
            if tail.sum() < 2:
                tail = np.arange(len(ts)) >= len(ts) - 3
            qf, pf = qs[tail].mean(axis=0), ps[tail].mean(axis=0)
            devj = np.abs(qs - qf).max(axis=1)
            devp = np.linalg.norm(ps[:, :3] - pf[:3], axis=1) * 1000.0
            st = settle_time(ts, devj, devp, cfg.c3_tol_rad, cfg.c3_tol_mm)
            if st is None:
                unstable += 1
                st = cfg.c3_window
            settles.append(st)
            i05 = int(np.argmin(np.abs(ts - cfg.settle_s)))
            dev05_mm.append(float(devp[i05]))
            dev05_rad.append(float(devj[i05]))
            for k in range(len(ts)):
                csvw.row("%s rep=%d" % (name, rep + 1), alvo=None, lido=list(qs[k]) + list(ps[k][:3]),
                         erro=[float(devj[k]), float(devp[k])],
                         extra=dict(mov=name, rep=rep + 1, t=float(ts[k])))
        rec = dict(mov=name, settle_max=float(max(settles)), settle_mean=float(np.mean(settles)),
                   dev_at_settle_s_mm=float(max(dev05_mm)), dev_at_settle_s_rad=float(max(dev05_rad)),
                   nao_estabilizou=unstable)
        summary.append(rec)
        all_settle.append(max(settles))
        worst_dev05_mm = max(worst_dev05_mm, rec["dev_at_settle_s_mm"])
        worst_dev05_rad = max(worst_dev05_rad, rec["dev_at_settle_s_rad"])
    io.move_joints(cfg.home, allow_home=True)

    print("\nPor movimento (tempo ate estabilizar; desvio ao valor final na espera atual de %.2f s):" % cfg.settle_s)
    print_table(["movimento", "assenta max s", "assenta medio s", "desvio mm", "desvio rad", "nao estab."],
                [(s["mov"], "%.2f" % s["settle_max"], "%.2f" % s["settle_mean"],
                  "%.3f" % s["dev_at_settle_s_mm"], "%.5f" % s["dev_at_settle_s_rad"], s["nao_estabilizou"])
                 for s in summary])
    worst = max(all_settle)
    rec_wait = math.ceil((worst + cfg.c3_margin_s) / cfg.c3_dt - 1e-9) * cfg.c3_dt
    out["moves"] = summary
    out["worst_settle_s"] = float(worst)
    out["recommended_settle_s"] = float(rec_wait)
    out["dev_at_current_wait_mm"] = worst_dev05_mm
    out["dev_at_current_wait_rad"] = worst_dev05_rad
    if any(s["nao_estabilizou"] for s in summary):
        print("\nAVISO: ha casos que nao estabilizaram dentro de %.1f s. Aumente c3_window ou revise as tolerancias." %
              cfg.c3_window)
    print("\nPior tempo de assentamento: %.2f s | espera recomendada: %.2f s (pior + %.2f s de folga, "
          "arredondada ao passo de %.2f s)" % (worst, rec_wait, cfg.c3_margin_s, cfg.c3_dt))
    print("Com a espera atual de %.2f s o pior desvio ao valor final foi %.3f mm / %.5f rad." %
          (cfg.settle_s, worst_dev05_mm, worst_dev05_rad))
    out["ok"] = True
    return out


# ----------------------------------------------------------------------------
# C4 - Repetibilidade e folga cartesiana
# ----------------------------------------------------------------------------
DIRS = {"+x": (1, 0), "-x": (-1, 0), "+y": (0, 1), "-y": (0, -1), "dir": None}


def _c4_grid(cfg):
    nx, ny = cfg.c4_grid
    d = cfg.approach_d
    xs = np.linspace(cfg.box_x[0] + d, cfg.box_x[1] - d, nx)
    ys = np.linspace(cfg.box_y[0] + d, cfg.box_y[1] - d, ny)
    return xs, ys


def mod_c4(ctx):
    io, cfg = ctx.io, ctx.cfg
    banner("C4 - REPETIBILIDADE E FOLGA CARTESIANA (grade no ar, orientacao fixa)")
    out = {"module": "C4"}
    ctx.safety_check("C4")
    xs, ys = _c4_grid(cfg)
    z = cfg.c4_z
    npts = len(xs) * len(ys)
    n_moves = npts * len(DIRS) * cfg.c4_n * 2 + len(cfg.c4_dists) * cfg.c4_n * 2
    print("Grade %dx%d em x[%.3f, %.3f] y[%.3f, %.3f] z=%.3f | orientacao roll %.2f pitch %.2f yaw %.2f" %
          (len(xs), len(ys), xs[0], xs[-1], ys[0], ys[-1], z, cfg.roll, cfg.pitch, cfg.yaw))
    print("5 modos de chegada (+x, -x, +y, -y, direto) x %d repeticoes, pre-ponto de %.0f mm. ~%d movimentos." %
          (cfg.c4_n, cfg.approach_d * 1000, n_moves))
    if not ctx.confirm_step("Area livre, SEM caneta. Duracao: ver o tempo medido ao fim (depende da latencia)."):
        out["skipped_run"] = True
        return out
    t_start = io.now()
    m0 = io.moves
    csvw = ctx.log.csv("C4")
    io.set_speed(cfg.speed_pct)
    xc, yc = float(np.mean(xs)), float(np.mean(ys))
    io.move_pose(io.fixed_pose(xc, yc, z))
    rows = []     # dict(ix, iy, dir, rep, err[6], q[6])

    def measure(target, tag, extra):
        p = io.read_pose()
        q = io.read_joints(settle=False)
        err = [(p[0] - target[0]) * 1000, (p[1] - target[1]) * 1000, (p[2] - target[2]) * 1000,
               p[3] - target[3], p[4] - target[4], p[5] - target[5]]
        csvw.row(tag, alvo=target, lido=p, erro=err, extra=dict(extra, joints=q))
        return err, q

    for ix, x in enumerate(xs):
        yseq = list(range(len(ys))) if ix % 2 == 0 else list(range(len(ys) - 1, -1, -1))
        for iy in yseq:
            y = float(ys[iy])
            tgt = io.fixed_pose(float(x), y, z)
            for dname, v in DIRS.items():
                for rep in range(cfg.c4_n):
                    if v is None:
                        if abs(x - xc) < 1e-9 and abs(y - yc) < 1e-9:
                            ref = io.fixed_pose(float(xs[0]), float(ys[0]), z)
                        else:
                            ref = io.fixed_pose(xc, yc, z)
                        io.move_pose(ref)
                    else:
                        io.move_pose(io.fixed_pose(float(x) - v[0] * cfg.approach_d,
                                                   y - v[1] * cfg.approach_d, z))
                    io.move_pose(tgt)
                    err, q = measure(tgt, "p(%d,%d) %s rep=%d" % (ix, iy, dname, rep + 1),
                                     dict(ix=ix, iy=iy, dir=dname, rep=rep + 1, phase="A"))
                    rows.append(dict(ix=ix, iy=iy, x=float(x), y=y, dir=dname, rep=rep, err=err, q=q))

    # --- analise fase A ---
    E = lambda sel: np.array([r["err"] for r in rows if sel(r)])
    print("\nFASE A - erro de posicao por modo de chegada (mm), todas as celulas e repeticoes:")
    tab, per_dir = [], {}
    for dname in DIRS:
        e = E(lambda r: r["dir"] == dname)
        n3 = np.linalg.norm(e[:, :3], axis=1)
        nxy = np.linalg.norm(e[:, :2], axis=1)
        per_dir[dname] = dict(mean3d=float(n3.mean()), max3d=float(n3.max()), meanxy=float(nxy.mean()),
                              dx=float(e[:, 0].mean()), dy=float(e[:, 1].mean()), dz=float(e[:, 2].mean()),
                              absdx=float(np.abs(e[:, 0]).mean()), absdy=float(np.abs(e[:, 1]).mean()))
        tab.append((dname, "%.2f" % n3.mean(), "%.2f" % n3.max(), "%+.2f" % e[:, 0].mean(),
                    "%+.2f" % e[:, 1].mean(), "%+.2f" % e[:, 2].mean()))
    print_table(["modo", "medio 3D", "max 3D", "dx medio", "dy medio", "dz medio"], tab)
    out["per_dir"] = per_dir

    # repetibilidade: dispersao em torno da media de cada (celula, modo)
    rep_rms = []
    for dname in DIRS:
        for ix in range(len(xs)):
            for iy in range(len(ys)):
                e = E(lambda r: r["dir"] == dname and r["ix"] == ix and r["iy"] == iy)[:, :3]
                if len(e) >= 2:
                    rep_rms.append(np.sqrt(np.mean(np.sum((e - e.mean(axis=0)) ** 2, axis=1))))
    out["repeatability_mm_rms"] = float(np.mean(rep_rms))
    out["repeatability_mm_max"] = float(np.max(rep_rms))
    print("Repetibilidade (dispersao em torno da media de cada celula e modo): RMS medio %.3f mm, pior %.3f mm" %
          (out["repeatability_mm_rms"], out["repeatability_mm_max"]))

    # mapas por modo
    out["maps"] = {}
    for dname in DIRS:
        grid = np.zeros((len(ys), len(xs)))
        for ix in range(len(xs)):
            for iy in range(len(ys)):
                e = E(lambda r: r["dir"] == dname and r["ix"] == ix and r["iy"] == iy)
                grid[iy, ix] = np.linalg.norm(e[:, :3], axis=1).mean()
        out["maps"][dname] = grid.tolist()
        print("\nMapa do erro 3D medio (mm), modo %s (linhas = y de %.3f a %.3f, colunas = x de %.3f a %.3f):" %
              (dname, ys[0], ys[-1], xs[0], xs[-1]))
        for iy in range(len(ys)):
            print("  y=%+.3f | " % ys[iy] + " ".join("%5.2f" % v for v in grid[iy]))

    # direcao recomendada por eixo
    sx = +1 if per_dir["+x"]["absdx"] <= per_dir["-x"]["absdx"] else -1
    sy = +1 if per_dir["+y"]["absdy"] <= per_dir["-y"]["absdy"] else -1
    out["approach_dir"] = [sx, sy]
    print("\nDirecao de chegada recomendada: x %s (|dx| medio +x %.2f vs -x %.2f mm), y %s (|dy| medio +y %.2f vs -y %.2f mm)" %
          ("+" if sx > 0 else "-", per_dir["+x"]["absdx"], per_dir["-x"]["absdx"],
           "+" if sy > 0 else "-", per_dir["+y"]["absdy"], per_dir["-y"]["absdy"]))
    print("(a chegada diagonal combinada e testada na fase B)")

    # --- fase B: distancia do pre-ponto, no centro, chegando na direcao recomendada ---
    print("\nFASE B - distancia do pre-ponto (centro da grade, chegada na direcao recomendada):")
    tgt = io.fixed_pose(xc, yc, z)
    sweep = []
    for dist in cfg.c4_dists:
        errs = []
        for rep in range(cfg.c4_n):
            pre = io.fixed_pose(xc - sx * dist, yc - sy * dist, z)
            io.move_pose(pre)
            io.move_pose(tgt)
            err, q = measure(tgt, "B d=%.1fmm rep=%d" % (dist * 1000, rep + 1),
                             dict(phase="B", dist=dist, rep=rep + 1))
            errs.append(err)
        e = np.array(errs)
        sweep.append(dict(dist_m=dist, mean_xy_mm=float(np.linalg.norm(e[:, :2], axis=1).mean()),
                          mean_3d_mm=float(np.linalg.norm(e[:, :3], axis=1).mean()),
                          std_xy_mm=float(np.linalg.norm(e[:, :2] - e[:, :2].mean(axis=0), axis=1).mean())))
    print_table(["pre-ponto mm", "erro xy medio mm", "erro 3D medio mm", "dispersao xy mm"],
                [("%.1f" % (s["dist_m"] * 1000), "%.3f" % s["mean_xy_mm"], "%.3f" % s["mean_3d_mm"],
                  "%.3f" % s["std_xy_mm"]) for s in sweep])
    best = min(s["mean_xy_mm"] for s in sweep)
    pick = next(s for s in sorted(sweep, key=lambda s: s["dist_m"]) if s["mean_xy_mm"] <= best + cfg.c4_dist_tol_mm)
    out["dist_sweep"] = sweep
    out["approach_dist_m"] = pick["dist_m"]
    print("Distancia recomendada: %.1f mm (menor distancia com erro xy ate %.2f mm acima do melhor, %.3f mm)" %
          (pick["dist_m"] * 1000, cfg.c4_dist_tol_mm, best))
    io.move_pose(io.fixed_pose(xc, yc, z))
    out["elapsed_s"] = io.now() - t_start
    out["moves"] = io.moves - m0
    print("Tempo medido do modulo: %.1f min (%d movimentos)" % (out["elapsed_s"] / 60.0, out["moves"]))
    out["grid_x"], out["grid_y"], out["grid_z"] = list(xs), list(ys), z
    out["ok"] = True
    return out


# ----------------------------------------------------------------------------
# C5 - Estabilidade do punho (usa os dados brutos do C4)
# ----------------------------------------------------------------------------
def load_c4_rows(ctx):
    path = ctx.log.find_file("C4.csv")
    if path is None:
        return None, None
    rows = []
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ex = json.loads(r["extra"]) if r["extra"] else {}
            if ex.get("phase") != "A":
                continue
            rows.append(dict(ix=ex["ix"], iy=ex["iy"], q=ex["joints"], tgt=json.loads(r["alvo"])))
    return rows, path


def largest_ok_rect(ok):
    """ok: matriz bool [iy][ix]. Maior retangulo (em celulas) so com True. Devolve (iy0, iy1, ix0, ix1) ou None."""
    ny, nx = ok.shape
    best, area = None, 0
    for a in range(ny):
        for b in range(a, ny):
            for c in range(nx):
                for d in range(c, nx):
                    if ok[a:b + 1, c:d + 1].all():
                        s = (b - a + 1) * (d - c + 1)
                        if s > area:
                            best, area = (a, b, c, d), s
    return best


def mod_c5(ctx):
    cfg = ctx.cfg
    banner("C5 - ESTABILIDADE DO PUNHO (analise dos dados do C4, nao move o robo)")
    out = {"module": "C5"}
    print("Limiares (CONFIRMAR): giro do punho vs centro %.3f rad, variacao no mesmo ponto %.3f rad." %
          (cfg.c5_warn_mean_rad, cfg.c5_warn_range_rad))
    try:
        v = ctx.ask("Giro maximo aceito em rad (Enter = %.3f): " % cfg.c5_warn_mean_rad, "")
        if v:
            cfg.c5_warn_mean_rad = float(v)
        v = ctx.ask("Variacao maxima no mesmo ponto em rad (Enter = %.3f): " % cfg.c5_warn_range_rad, "")
        if v:
            cfg.c5_warn_range_rad = float(v)
    except ValueError:
        print("Valor invalido, mantendo os limiares.")
    out["thresholds"] = dict(mean_rad=cfg.c5_warn_mean_rad, range_rad=cfg.c5_warn_range_rad)
    rows, path = load_c4_rows(ctx)
    if not rows:
        print("Sem dados do C4 (nem neste run nem em runs anteriores). Rode o C4 antes.")
        out["ok"] = False
        return out
    print("Dados: %s (%d medicoes)" % (path, len(rows)))
    nx = max(r["ix"] for r in rows) + 1
    ny = max(r["iy"] for r in rows) + 1
    xs = {}
    ys = {}
    mean_q = np.zeros((ny, nx, 3))
    rng_q = np.zeros((ny, nx, 3))
    for iy in range(ny):
        for ix in range(nx):
            sel = [r for r in rows if r["ix"] == ix and r["iy"] == iy]
            q = np.array([r["q"][3:6] for r in sel])
            mean_q[iy, ix] = q.mean(axis=0)
            rng_q[iy, ix] = q.max(axis=0) - q.min(axis=0)
            xs[ix], ys[iy] = sel[0]["tgt"][0], sel[0]["tgt"][1]
    cy, cx = ny // 2, nx // 2
    ref = mean_q[cy, cx]
    rot = np.abs(mean_q - ref).max(axis=2)
    rngm = rng_q.max(axis=2)
    ok = (rot <= cfg.c5_warn_mean_rad) & (rngm <= cfg.c5_warn_range_rad)
    print("Referencia (celula central) J4,J5,J6 medios: %s rad" % r4(ref))
    print("\nGiro do punho em relacao ao centro (max |dJ4,dJ5,dJ6|, rad) e variacao no proprio ponto (max faixa, rad):")
    for iy in range(ny):
        print("  y=%+.3f | " % ys[iy] + " ".join("%6.3f/%5.3f%s" % (rot[iy, ix], rngm[iy, ix], " " if ok[iy, ix] else "!")
                                                for ix in range(nx)))
    print("  (x das colunas: %s; '!' = acima do limiar: giro > %.3f ou variacao > %.3f rad, CONFIRMAR)" %
          (", ".join("%.3f" % xs[i] for i in range(nx)), cfg.c5_warn_mean_rad, cfg.c5_warn_range_rad))
    # tendencia linear das juntas do punho com x e y
    A = np.array([[xs[ix], ys[iy], 1.0] for iy in range(ny) for ix in range(nx)])
    trend = {}
    for k, name in enumerate(("J4", "J5", "J6")):
        b = mean_q[:, :, k].reshape(-1)
        coef = np.linalg.lstsq(A, b, rcond=None)[0]
        trend[name] = dict(rad_per_m_x=float(coef[0]), rad_per_m_y=float(coef[1]))
    print("\nTendencia das juntas do punho com a posicao (rad por m):")
    for name, t in trend.items():
        print("  %s: x %+.3f | y %+.3f" % (name, t["rad_per_m_x"], t["rad_per_m_y"]))
    out["rot_rad"] = rot.tolist()
    out["range_rad"] = rngm.tolist()
    out["ok_map"] = ok.tolist()
    out["trend"] = trend
    rect = largest_ok_rect(ok)
    if rect is None:
        print("\nNenhuma celula dentro dos limiares: revise os limiares ou a orientacao fixa.")
        out["workspace_pref"] = None
    else:
        a, b, c, d = rect
        out["workspace_pref"] = dict(x=[xs[c], xs[d]], y=[ys[a], ys[b]], cells=[b - a + 1, d - c + 1])
        print("\nSub-area preferencial (maior retangulo de celulas dentro dos limiares): x [%.3f, %.3f] y [%.3f, %.3f]"
              " (%dx%d celulas)" % (xs[c], xs[d], ys[a], ys[b], d - c + 1, b - a + 1))
    out["ok"] = True
    return out


# ----------------------------------------------------------------------------
# Console gravado em arquivo + resumo do run
# ----------------------------------------------------------------------------
SCRIPT_VERSION = "1.0"


class Tee:
    """Copia tudo que vai para a tela (stdout e stderr) para o arquivo console.log do run."""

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


def _pyniryo_version():
    try:
        from importlib.metadata import version
        return version("pyniryo")
    except Exception:
        return "?"


def _fmt(v, nd=4, sign=False):
    if v is None:
        return "-".rjust(9)
    try:
        return (("%" + ("+" if sign else "") + "." + str(nd) + "f") % v).rjust(9)
    except Exception:
        return str(v).rjust(9)


def _status_line(key, res):
    if res is None:
        return "nao rodou"
    if "error" in res:
        return "ERRO: %s" % res["error"]
    if res.get("skipped_run") or res.get("skipped"):
        return "pulado"
    return ("ok" if res.get("ok") else "concluido sem ok") + (" (%.0f s)" % res["wall_s"] if "wall_s" in res else "")


def summarize_run(ctx):
    R = ctx.results
    L = []
    open_items = []

    L.append("STATUS POR MODULO")
    for k in MODS:
        st = _status_line(k, R.get(k))
        L.append("  %-3s %s" % (k, st))
        if k in R and ("error" in R[k]):
            open_items.append("%s falhou: %s" % (k, R[k]["error"]))
        elif k not in R:
            open_items.append("%s nao rodou" % k)

    L.append("")
    L.append("RESULTADOS (numeros)")
    c0 = R.get("C0")
    if c0 and "hw" in c0:
        hw = c0["hw"]
        L.append("C0: Raspberry %.1f C | motores (max) %.1f C | hardware_version %s | calibration_needed %s" %
                 (hw["rpi_temp"], max(hw["motor_temps"]) if hw["motor_temps"] else float("nan"),
                  hw["hardware_version"], hw["calibration_needed"]))
        L.append("    tensoes: %s" % ", ".join("%s %.1f" % (n, v) for n, v in zip(hw["motor_names"], hw["motor_volts"])))
        L.append("    erros de hardware: %s | error_message: %r" %
                 ([(n, e) for n, e in zip(hw["motor_names"], hw["hw_errors"]) if _is_err(e)] or "nenhum", hw["error_message"]))
        L.append("    ferramenta: %s | latencia get_joints: media %.1f ms, max %.1f ms | inverse_kinematics: %s" %
                 (c0.get("tool"), c0["latency_s"]["mean"] * 1e3, c0["latency_s"]["max"] * 1e3, c0.get("ik_ok")))
        for lvl, txt in c0.get("issues", []):
            L.append("    [%s] %s" % (lvl, txt))
            if lvl in ("SOFT", "ABORT", "WARN"):
                open_items.append("C0 %s: %s" % (lvl, txt))
    c1 = R.get("C1")
    if c1 and "calibration_needed_after" in c1:
        L.append("C1: calibration_needed antes %s, depois %s | diferenca max do repouso vs referencia: %.4f rad" %
                 (c1.get("calibration_needed_before"), c1["calibration_needed_after"],
                  max(abs(a) for a in c1["rest_diff_vs_ref"])))
    z0 = R.get("Z0")
    if z0 and "err" in z0:
        L.append("Z0: erro das juntas em 0 rad: %s (max %.4f rad)" % (r4(z0["err"]), max(abs(e) for e in z0["err"])))
    c2 = R.get("C2")
    if c2 and "joints" in c2:
        L.append("C2 (erros em rad; ganho adimensional; folga = chega+ menos chega-): %d movimentos em %.1f min" %
                 (c2.get("moves", 0), c2.get("elapsed_s", 0) / 60.0))
        L.append("    junta    n   offset     ganho      folga  dispers.  max|e|   direto    chega+    chega-")
        for name, j in c2["joints"].items():
            b = j["mean_err_by_sense"]
            L.append("    %-5s %4d  %s %s %s %s %s %s %s %s" % (
                name, j["n"], _fmt(j["offset"], 4, True), _fmt(j["gain"], 4, True), _fmt(j["folga"], 4, True),
                _fmt(j["dispersao"], 4), _fmt(j["max_abs_err"], 4), _fmt(b["direto"], 4, True),
                _fmt(b["chega_mais"], 4, True), _fmt(b["chega_menos"], 4, True)))
        for name, j in c2["joints"].items():
            L.append("    %s: %s" % (name, j["rec"]))
        L.append("    maior movimento das outras juntas: %.4f rad | juntas puladas por limite: %d" %
                 (c2.get("max_other_joint_move_rad", 0.0), len(c2.get("skipped_targets", []))))
        for s in c2.get("skipped_targets", []):
            L.append("    pulado: " + s)
    c3 = R.get("C3")
    if c3 and "moves" in c3:
        L.append("C3: pior assentamento %.2f s | espera recomendada %.2f s | com a espera atual: %.3f mm, %.5f rad" %
                 (c3["worst_settle_s"], c3["recommended_settle_s"], c3["dev_at_current_wait_mm"],
                  c3["dev_at_current_wait_rad"]))
        for m in c3["moves"]:
            L.append("    %-24s assenta max %.2f s | desvio na espera atual %.3f mm | nao estabilizou: %d" %
                     (m["mov"], m["settle_max"], m["dev_at_settle_s_mm"], m["nao_estabilizou"]))
            if m["nao_estabilizou"]:
                open_items.append("C3 %s: %d repeticoes nao estabilizaram" % (m["mov"], m["nao_estabilizou"]))
    c4 = R.get("C4")
    if c4 and "per_dir" in c4:
        L.append("C4: %d movimentos em %.1f min | repetibilidade RMS %.3f mm, pior %.3f mm" %
                 (c4.get("moves", 0), c4.get("elapsed_s", 0) / 60.0, c4["repeatability_mm_rms"],
                  c4["repeatability_mm_max"]))
        L.append("    modo   medio3D   max3D     dx       dy       dz   (mm)")
        for d, v in c4["per_dir"].items():
            L.append("    %-4s %8.2f %8.2f %+8.2f %+8.2f %+8.2f" % (d, v["mean3d"], v["max3d"], v["dx"], v["dy"], v["dz"]))
        L.append("    direcao de chegada recomendada [x, y]: %s | pre-ponto recomendado: %.1f mm" %
                 (c4["approach_dir"], c4["approach_dist_m"] * 1000))
        L.append("    varredura do pre-ponto (mm -> erro xy medio mm): " +
                 ", ".join("%.1f->%.3f" % (s["dist_m"] * 1000, s["mean_xy_mm"]) for s in c4["dist_sweep"]))
    c5 = R.get("C5")
    if c5 and "ok_map" in c5:
        L.append("C5: limiares giro %.3f rad / variacao %.3f rad | sub-area preferencial: %s" %
                 (c5["thresholds"]["mean_rad"], c5["thresholds"]["range_rad"], c5.get("workspace_pref")))
        L.append("    tendencia do punho (rad por m): " +
                 "; ".join("%s x %+.3f y %+.3f" % (n, t["rad_per_m_x"], t["rad_per_m_y"]) for n, t in c5["trend"].items()))
        if c5.get("workspace_pref") is None:
            open_items.append("C5: nenhuma celula dentro dos limiares")
    elif c5 and c5.get("ok") is False:
        open_items.append("C5 sem dados do C4")
    return L, open_items


def write_run_summary(ctx, final=True):
    """Gera calib_runs/<run>/resumo_run.txt (resumo + config + console completo)."""
    try:
        io, cfg = ctx.io, ctx.cfg
        L = []
        L.append("RESUMO DO RUN | SUTURA | calib_ned.py | %s" % SCRIPT_VERSION)
        L.append("data/hora: %s | modo: %s | ip: %s" % (datetime.datetime.now().isoformat(timespec="seconds"),
                                                       "SIMULACAO (nada veio do robo)" if io.sim else "ROBO REAL", cfg.ip))
        L.append("python %s | pyniryo %s | numpy %s" % (sys.version.split()[0], _pyniryo_version(), np.__version__))
        L.append("pasta do run: %s | duracao ate agora: %.1f min | estado: %s" %
                 (ctx.log.dir, (time.time() - ctx.t_start) / 60.0, "FINAL" if final else "PARCIAL (run em andamento)"))
        L.append("")
        summ, open_items = summarize_run(ctx)
        L += summ
        L.append("")
        L.append("PENDENCIAS / AVISOS DETECTADOS")
        L += ["  - " + o for o in open_items] or ["  (nenhum)"]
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
# Modo automatico: um Enter inicial, depois nenhuma pergunta
# ----------------------------------------------------------------------------
AUTO_SEQ = ["C0", "C1", "Z0", "C2", "C3", "C4", "C5"]


def run_auto(ctx):
    banner("CALIBRACAO AUTOMATICA COMPLETA: %s" % ", ".join(AUTO_SEQ))
    print("Depois do Enter inicial NAO HA MAIS PERGUNTAS. Confirme antes:")
    print("  - area livre ao redor e ACIMA do braco (o Z0 leva as 6 juntas a 0 rad), SEM caneta na garra")
    print("  - ping -t estavel; PC sem suspensao/hibernacao; voce perto do botao fisico / fonte")
    print("  - duracao: varias dezenas de minutos (C2 ~900 movimentos, C4 ~1300); o tempo medido sai no log")
    print("  - se o C1 achar calibration_needed = True, calibra sozinho; NAO forca nova calibracao")
    print("  - todos os modulos usam as contagens completas e os limiares padrao do CONFIG")
    print("Parar: Ctrl+C, ou p / Esc entre movimentos. Parada imediata = botao fisico / fonte.")
    r = input("Enter = iniciar, q = cancelar: ").strip().lower()
    if r == "q":
        return False
    # aceite unico de avisos de hardware que nao sao ABORT (decidido agora, nao durante a corrida)
    hs = ctx.io.hw_status()
    for lvl, txt in evaluate_hw(ctx.cfg, hs):
        if lvl == "SOFT" and txt not in ctx.accepted_soft:
            a = input("Erro de hardware reportado: %s\nAceitar e seguir em modo automatico? (s/N): " % txt).strip().lower()
            if a != "s":
                print("Cancelado: erro de hardware nao aceito.")
                return False
            ctx.accepted_soft.add(txt)
    old_yes = ctx.args.yes
    ctx.args.yes = True            # a partir daqui: confirma tudo, usa os valores padrao
    ctx.auto = True
    try:
        ok = run_sequence(ctx, AUTO_SEQ)
    finally:
        ctx.args.yes = old_yes
        ctx.auto = False
    print("\n" + "=" * 74)
    print("CALIBRACAO AUTOMATICA %s" % ("CONCLUIDA" if ok else "INTERROMPIDA (veja o motivo acima)"))
    print("=" * 74)
    return ok


# ----------------------------------------------------------------------------
# Menu e main
# ----------------------------------------------------------------------------
MODS = {
    "C0": ("Pre-checagem (hardware, ferramenta, latencia, pose)", mod_c0),
    "C1": ("Calibracao de motores", mod_c1),
    "Z0": ("Levar as 6 juntas para 0 rad (partida limpa)", mod_z0),
    "C2": ("Juntas (offset, ganho, folga, dispersao)", mod_c2),
    "C3": ("Tempo de assentamento", mod_c3),
    "C4": ("Repetibilidade e folga cartesiana (grade)", mod_c4),
    "C5": ("Estabilidade do punho (usa dados do C4)", mod_c5),
}
FUTURE = {
    "C6": "TCP da caneta (pivo)  [a implementar]",
    "C7": "Plano da superficie  [a implementar]",
    "C8": "Precisao real (cruzes no papel)  [a implementar]",
    "C9": "Deriva termica  [a implementar]",
    "C10": "Relatorio e calib_params.json  [a implementar]",
}
SEQ_NO_PEN = ["C0", "C1", "Z0", "C2", "C3", "C4", "C5"]

HELP = """
Parada: Ctrl+C, ou a tecla p / Esc entre dois movimentos (Windows). A PyNiryo 1.0.5 nao tem funcao de stop:
o movimento em curso termina e so entao o script sobe para z seguro. Parada imediata = botao fisico / fonte.
Cada modulo pede confirmacao antes de mover: Enter executa, p pula, q sai da suite.
Opcao a = automatico: um Enter inicial e nenhuma pergunta depois. Todo run gera resumo_run.txt na pasta do run.
Resultados: calib_runs/<data_hora>/ (CSV por modulo + summary_Cx.json). Modulos que dependem de outros
(C5 usa o C4) leem o ultimo run quando nao ha dado neste run.
"""


def run_module(ctx, key):
    name, fn = MODS[key]
    t0 = time.time()
    try:
        res = fn(ctx)
    except SafetyError as e:
        print("\nSEGURANCA: %s" % e)
        res = {"module": key, "error": "SafetyError: %s" % e}
    except (PanicStop, KeyboardInterrupt, QuitSuite):
        raise
    except Exception as e:
        import traceback
        traceback.print_exc()
        print("\nERRO no modulo %s: %s: %s" % (key, type(e).__name__, e))
        print("Copie esta mensagem completa para analise.")
        res = {"module": key, "error": "%s: %s" % (type(e).__name__, e)}
    res["wall_s"] = time.time() - t0
    ctx.results[key] = res
    ctx.log.save_summary(key, res)
    return res


def run_sequence(ctx, keys):
    for key in keys:
        res = run_module(ctx, key)
        write_run_summary(ctx, final=False)
        if key == "C0" and not res.get("ok"):
            print("\nSequencia interrompida: C0 nao liberou o robo.")
            return False
        if "error" in res:
            print("\nSequencia interrompida em %s." % key)
            return False
    return True


def menu(ctx):
    while True:
        banner("SUTURA - suite de calibracao do Ned 1%s" % ("   [MODO SIMULACAO]" if ctx.io.sim else ""))
        for k, (n, _) in MODS.items():
            done = "ok" if ctx.results.get(k, {}).get("ok") else "  "
            print("  %-3s [%s] %s" % (k, done, n))
        for k, n in FUTURE.items():
            print("  %-3s [--] %s" % (k, n))
        print("  a   CALIBRACAO AUTOMATICA completa sem caneta (C0, C1, Z0, C2 a C5): 1 Enter e roda sozinha")
        print("  m   mesma sequencia, mas pedindo confirmacao a cada modulo")
        print("  b   rodar tudo com caneta (ainda nao implementado)")
        print("  h   ajuda e teclas        q   sair")
        r = input("Escolha: ").strip().upper()
        if r in ("Q", ""):
            if r == "Q":
                return
            continue
        if r == "H":
            print(HELP)
        elif r == "A":
            run_auto(ctx)
        elif r == "M":
            run_sequence(ctx, SEQ_NO_PEN)
        elif r == "B":
            print("Ainda nao implementado: C6..C10.")
        else:
            key = "Z0" if r == "Z" else (r if r[0] in "CZ" else "C" + r)
            if key in MODS:
                run_module(ctx, key)
            elif key in FUTURE:
                print("Modulo %s ainda nao disponivel (%s)." % (key, FUTURE[key].strip()))
            else:
                print("Opcao invalida.")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Suite de calibracao do Niryo Ned 1 (SUTURA)")
    ap.add_argument("--sim", action="store_true", help="robo falso, sem hardware")
    ap.add_argument("--yes", action="store_true", help="nao pergunta nada (confirma tudo)")
    ap.add_argument("--auto", action="store_true",
                    help="pula o menu: checklist + 1 Enter e roda a calibracao automatica completa")
    ap.add_argument("--only", default="", help="lista de modulos em sequencia, ex. C0,C2 (sem menu)")
    ap.add_argument("--ip", default=None)
    ap.add_argument("--seed", type=int, default=1, help="semente do --sim")
    ap.add_argument("--sim-fault", choices=["temp", "error", "calib"], default=None,
                    help="injeta uma falha no --sim para testar a seguranca")
    ap.add_argument("--out", default="calib_runs")
    ap.add_argument("--fast", action="store_true",
                    help="versao curta para testar o fluxo (menos repeticoes e grade 3x3); NAO usar para calibrar")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    cfg = Config()
    if args.ip:
        cfg.ip = args.ip
    if args.fast:
        cfg.c2_n = cfg.c3_n = cfg.c4_n = 2
        cfg.c4_grid = (3, 3)
        cfg.c2_amps = (0.1, 0.3)
        print("MODO --fast: contagens reduzidas. Resultados NAO servem para calibrar.")

    if args.sim:
        sim = SimNiryo(args.seed, args.sim_fault)
        connect = lambda: sim
        print("MODO SIMULACAO: nada abaixo veio do robo real.")
    else:
        def connect():
            from pyniryo import NiryoRobot
            return NiryoRobot(cfg.ip)
        print("Conectando em %s ..." % cfg.ip)

    try:
        io = RobotIO(cfg, connect, sim=args.sim)
    except Exception as e:
        print("\nNAO CONSEGUI CONECTAR AO ROBO em %s (%s: %s)" % (cfg.ip, type(e).__name__, e))
        print("Verifique, nesta ordem:")
        print("  1. ping %s responde?  (PC deve estar em 169.254.200.10 / 255.255.0.0, sem gateway: ipconfig)" % cfg.ip)
        print("  2. Test-NetConnection %s -Port 40001   (TcpTestSucceeded deve ser True)" % cfg.ip)
        print("  3. outro programa conectado ao robo? (Get-Process python; Niryo Studio aberto?)")
        print("  4. robo ligado e com LED normal; se travou, desligue/ligue a fonte e espere o boot completo")
        print("  5. alternativa: hotspot do robo, python calib_ned.py --ip 10.10.10.10")
        return 4
    log = RunLog(args.out, args.sim)
    ctx = Ctx(cfg, io, log, args)
    ctx.console_path = os.path.join(log.dir, "console.log")
    console_f = open(ctx.console_path, "w", encoding="utf-8")
    real_out, real_err = sys.stdout, sys.stderr
    sys.stdout, sys.stderr = Tee(real_out, console_f), Tee(real_err, console_f)
    print("calib_ned.py %s | %s" % (SCRIPT_VERSION, "SIMULACAO" if args.sim else "ROBO REAL em " + cfg.ip))
    print("Pasta deste run:", log.dir)
    t_start = time.time()
    code = 0
    try:
        print("Testando a comunicacao com o robo (limite de velocidade %d%%) ..." % cfg.speed_pct)
        try:
            io.set_speed(cfg.speed_pct)
            print("Comunicacao ok.")
        except Exception as e:
            print("Aviso: velocidade nao limitada:", e)
        if args.auto:
            code = 0 if run_auto(ctx) else 1
        elif args.only:
            keys = [k.strip().upper() for k in args.only.split(",") if k.strip()]
            bad = [k for k in keys if k not in MODS]
            if bad:
                print("Modulos invalidos:", bad)
                return 2
            ok = run_sequence(ctx, keys)
            code = 0 if ok else 1
        else:
            menu(ctx)
    except (PanicStop, KeyboardInterrupt):
        io.panic()
        code = 3
    except (QuitSuite, EOFError):
        print("\nSaindo a pedido.")
    finally:
        try:
            summary = dict(config=asdict(cfg), sim=args.sim, wall_s=time.time() - t_start,
                           modules={k: {kk: vv for kk, vv in v.items() if kk in ("ok", "error", "wall_s")}
                                    for k, v in ctx.results.items()})
            with open(os.path.join(log.dir, "run_summary.json"), "w", encoding="utf-8") as f:
                json.dump(summary, f, indent=2, default=_json_default)
        finally:
            log.close()
            io.close()
            print("Conexao encerrada. Logs em", log.dir)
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
