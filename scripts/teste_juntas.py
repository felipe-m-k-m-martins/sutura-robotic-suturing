# teste_juntas.py - SUTURA
# Verifica a calibracao do Ned 1: move cada junta isoladamente a partir da HOME,
# le a posicao apos 0,5 s e mede o erro. Repete N vezes por alvo.
# Rodar no PC (PowerShell): python teste_juntas.py
# Antes: area livre, SEM caneta na garra, cabo Ethernet com ping estavel.

import time
import math
from pyniryo import NiryoRobot

IP = "169.254.200.200"
VELOCIDADE = 30          # % da velocidade maxima
ESPERA = 0.5             # s antes de ler (regra dos testes anteriores)
N_REPETICOES = 3
LIMITE_AVISO_RAD = 0.02  # so para destacar erros grandes (~1,15 graus)

HOME = [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]

# Deslocamentos por junta (rad) a partir da HOME.
# J2 so negativo (limite superior 0,611) e J3 so positivo (perto do limite inferior).
DESLOCAMENTOS = {
    0: [+0.3, -0.3],   # J1
    1: [-0.3],         # J2
    2: [+0.3],         # J3
    3: [+0.3, -0.3],   # J4
    4: [+0.3, -0.3],   # J5
    5: [+0.3, -0.3],   # J6
}


def mover_e_ler(robo, alvo):
    robo.move_joints(alvo)
    time.sleep(ESPERA)
    return robo.get_joints()


def main():
    robo = NiryoRobot(IP)
    try:
        robo.set_learning_mode(False)
        robo.set_arm_max_velocity(VELOCIDADE)

        inicial = robo.get_joints()
        print("Juntas iniciais:", [round(v, 4) for v in inicial])

        lida = mover_e_ler(robo, HOME)
        print("HOME lida:      ", [round(v, 4) for v in lida])

        resultados = []
        for j, desl_lista in DESLOCAMENTOS.items():
            for d in desl_lista:
                alvo = list(HOME)
                alvo[j] += d
                erros = []
                for _ in range(N_REPETICOES):
                    mover_e_ler(robo, HOME)
                    lido = mover_e_ler(robo, alvo)
                    erros.append(lido[j] - alvo[j])
                    # confirma que as outras juntas nao se mexeram
                    outras = max(abs(lido[k] - HOME[k]) for k in range(6) if k != j)
                emax = max(abs(e) for e in erros)
                resultados.append((j + 1, d, erros, emax, outras))

        mover_e_ler(robo, HOME)

        print("\nJunta | desloc (rad) | erro max (rad) | erro max (graus) | outras juntas (rad) | aviso")
        for jn, d, erros, emax, outras in resultados:
            aviso = "VERIFICAR" if emax > LIMITE_AVISO_RAD else "ok"
            print(f"  J{jn}  |   {d:+.2f}      |    {emax:.4f}      |     {math.degrees(emax):.3f}       |"
                  f"       {outras:.4f}        | {aviso}")

        print("\nErros individuais (rad):")
        for jn, d, erros, _, _ in resultados:
            print(f"  J{jn} {d:+.2f}: " + ", ".join(f"{e:+.4f}" for e in erros))

        print("\nRobo parado na HOME. Cole esta saida no chat.")
    finally:
        robo.close_connection()


if __name__ == "__main__":
    main()
