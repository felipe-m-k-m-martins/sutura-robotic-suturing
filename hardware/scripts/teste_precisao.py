# Diagnostico de precisao do Niryo Ned (software 3.1.1, PyNiryo 1.0.5)
# Rodar: python teste_precisao.py
#
# Compara 4 configuracoes no mesmo quadrado de 8 cm:
#   A) move_pose        com pitch 1.57 (ferramenta exatamente para baixo)
#   B) move_linear_pose com pitch 1.57
#   C) move_pose        com pitch 1.50 (levemente inclinada)
#   D) move_linear_pose com pitch 1.50
# Para cada canto mostra o erro em mm e a "fracao" do trajeto percorrido
# (1.00 = chegou ao alvo, 0.70 = parou a 70% do caminho).
#
# Antes de rodar: braco livre, mesa sem objetos no alcance, ninguem perto do braco.

import math
import time

from pyniryo import NiryoRobot

IP_ROBO = "169.254.200.200"
VELOCIDADE = 30
X0, Y0, Z0 = 0.25, 0.0, 0.22   # centro do quadrado (m)
LADO = 0.08                    # m
ESPERA = 0.5                   # s antes de ler a pose

CONFIGS = [
    ("A", "pose",   1.57),
    ("B", "linear", 1.57),
    ("C", "pose",   1.50),
    ("D", "linear", 1.50),
]


def perguntar(titulo):
    print("\n" + "=" * 70)
    print(titulo)
    print("=" * 70)
    r = input("Enter para executar, 'p' para pular, 'q' para sair: ").strip().lower()
    if r == "q":
        raise KeyboardInterrupt
    return r != "p"


def erros_hardware(robot):
    try:
        hs = robot.get_hardware_status()
        return list(zip(hs.motor_names, hs.hardware_errors))
    except Exception as e:
        return f"indisponivel ({e})"


def mover(robot, metodo, alvo):
    if metodo == "linear":
        robot.move_linear_pose(alvo)
    else:
        robot.move_pose(alvo)


def xyz(robot):
    p = robot.get_pose()
    return (p.x, p.y, p.z)


robot = NiryoRobot(IP_ROBO)
print("Conectado em", IP_ROBO)
juntas_iniciais = None
resumo = []

try:
    try:
        robot.set_arm_max_velocity(VELOCIDADE)
    except Exception as e:
        print("Aviso: velocidade nao limitada:", e)

    robot.calibrate_auto()
    juntas_iniciais = robot.get_joints()
    print("Erros de hardware no inicio:", erros_hardware(robot))

    h = LADO / 2
    cantos = [(X0 + h, Y0 + h), (X0 + h, Y0 - h), (X0 - h, Y0 - h),
              (X0 - h, Y0 + h), (X0 + h, Y0 + h)]

    for nome, metodo, pitch in CONFIGS:
        if not perguntar(f"Config {nome}: {metodo}, pitch = {pitch}"):
            continue

        centro = [X0, Y0, Z0, 0.0, pitch, 0.0]
        robot.move_pose(centro)
        time.sleep(ESPERA)
        anterior = xyz(robot)

        erros = []
        print(f"{'canto':>5} {'alvo (mm)':>16} {'obtido (mm)':>22} {'erro':>7} {'fracao':>7}")
        for i, (cx, cy) in enumerate(cantos, 1):
            alvo = [cx, cy, Z0, 0.0, pitch, 0.0]
            try:
                mover(robot, metodo, alvo)
            except Exception as e:
                print(f"{i:>5}  ERRO no movimento: {e}")
                anterior = xyz(robot)
                continue
            time.sleep(ESPERA)
            obt = xyz(robot)

            erro = math.dist(obt, (cx, cy, Z0)) * 1000
            d = [cx - anterior[0], cy - anterior[1], Z0 - anterior[2]]
            a = [obt[k] - anterior[k] for k in range(3)]
            dd = sum(v * v for v in d)
            frac = sum(a[k] * d[k] for k in range(3)) / dd if dd > 1e-9 else 1.0
            erros.append(erro)

            print(f"{i:>5} ({cx*1000:6.1f},{cy*1000:6.1f}) "
                  f"({obt[0]*1000:6.1f},{obt[1]*1000:6.1f},{obt[2]*1000:6.1f}) "
                  f"{erro:6.2f} {frac:7.2f}")
            anterior = obt

        if erros:
            media = sum(erros) / len(erros)
            print(f"Config {nome}: erro medio {media:.2f} mm, maximo {max(erros):.2f} mm")
            resumo.append((nome, metodo, pitch, media, max(erros)))

    print("\n" + "=" * 70)
    print("RESUMO")
    print("=" * 70)
    for nome, metodo, pitch, media, maximo in resumo:
        print(f"{nome}: {metodo:6s} pitch {pitch:4.2f}  ->  medio {media:6.2f} mm  maximo {maximo:6.2f} mm")
    print("\nErros de hardware no fim:", erros_hardware(robot))

    if perguntar("Voltar a posicao inicial"):
        robot.move_joints(juntas_iniciais)

except KeyboardInterrupt:
    print("\nInterrompido pelo usuario.")
except Exception as e:
    print("\nERRO:", type(e).__name__, e)
    print("Copie esta mensagem completa para analise.")
finally:
    robot.close_connection()
    print("Conexao encerrada")
