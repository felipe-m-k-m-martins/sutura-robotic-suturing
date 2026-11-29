# Zigue-zague simulando uma sutura continua, com caneta, no Niryo Ned
# (software 3.1.1, PyNiryo 1.0.5)
# Rodar: python teste_zigzag.py
#
# Superficie recomendada: a caixa de papelao do Ned, presa na mesa.
# NAO usar sobre o corpo de uma pessoa no modo "contato".
#
# Fluxo:
#   1. modo (contato ou ar)
#   2. altura de partida
#   3. ajuste com a garra aberta e fechamento da garra
#   4. ajuste fino da altura nas DUAS PONTAS da incisao (compensa
#      superficie inclinada ou o braco descendo mais de um lado)
#   5. menu em loop: executar a sutura, reajustar as alturas ou finalizar
#
# Cada sutura = incisao (reta) + zigue-zague. No fim, a caneta sobe, passa por cima
# e desce na vertical ate o ponto onde a garra foi fechada no passo 3.

import time

from pyniryo import NiryoRobot

IP_ROBO = "169.254.200.200"
VELOCIDADE = 20                # % da velocidade maxima
PITCH = 1.50                   # orientacao padrao definida nos testes
X0, Y0 = 0.25, 0.0             # centro da incisao (m)
Z_INICIAL = 0.12               # altura de partida padrao (m)
COMPRIMENTO = 0.040            # comprimento da incisao (m)
AMPLITUDE = 0.005              # distancia de cada lado da incisao (m)
N_PONTOS = 6                   # numero de pontos de sutura
PASSO_AJUSTE = 0.0005          # passo fino do ajuste (m)
PRESSAO = 0.0003               # quanto descer alem do contato no modo contato (m)
ALTURA_AR = 0.005              # altura acima da superficie no modo ar (m)
SUBIDA = 0.015                 # quanto levantar a caneta entre tracos (m)
RETORNO_ACIMA = 0.0            # m acima do ponto da garra ao voltar (0 = exatamente o ponto)
PLANO = "inclinado"            # "inclinado" = segue as duas pontas | "horizontal" = altura unica (media)
MEDIR_Z = True                 # mede a altura real em cada vertice e mostra comparacao
OFFSET_ZIGZAG = 0.0005        # m somados a altura so no zigue-zague (negativo = mais fundo)

Y_INI = Y0 - COMPRIMENTO / 2
Y_FIM = Y0 + COMPRIMENTO / 2


def pose(x, y, z):
    return [x, y, z, 0.0, PITCH, 0.0]


def linear(robot, x, y, z):
    robot.move_linear_pose(pose(x, y, z))


def perguntar(texto):
    r = input(texto).strip().lower()
    if r == "q":
        raise KeyboardInterrupt
    return r


def ajustar_altura(robot, x, y, z, titulo):
    print(titulo)
    print("  Enter = desce 0,5 mm | 'sp' = sobe 0,5 mm | 'g' = desce 5 mm | 's' = sobe 2 mm")
    print("  'z 85' = vai direto para z = 85 mm | 'ok' = confirmar | 'q' = sair")
    linear(robot, x, y, z)
    while True:
        r = perguntar(f"z = {z*1000:6.1f} mm > ")
        if r == "ok":
            return z
        elif r.startswith("z "):
            try:
                z = float(r.split()[1]) / 1000
            except ValueError:
                print("Valor invalido")
                continue
        elif r == "g":
            z -= 0.005
        elif r == "s":
            z += 0.002
        elif r == "sp":
            z += PASSO_AJUSTE
        else:
            z -= PASSO_AJUSTE
        linear(robot, x, y, z)


def ajustar_pontas(robot, z_ref):
    # Mede o contato no inicio e no fim da incisao; entre os dois a altura e interpolada
    z_ini = ajustar_altura(robot, X0, Y_INI, z_ref,
                           "\nPONTA INICIAL da incisao: ajuste ate a ponta encostar de leve.")
    linear(robot, X0, Y_INI, z_ini + SUBIDA)
    z_fim = ajustar_altura(robot, X0, Y_FIM, z_ini + SUBIDA,
                           "\nPONTA FINAL da incisao: ajuste ate a ponta encostar de leve.")
    linear(robot, X0, Y_FIM, z_fim + SUBIDA)
    print(f"Plano: {PLANO}. Contato: inicio {z_ini*1000:.1f} mm, fim {z_fim*1000:.1f} mm "
          f"(diferenca {(z_fim - z_ini)*1000:+.1f} mm)")
    return z_ini, z_fim


robot = NiryoRobot(IP_ROBO)
print("Conectado em", IP_ROBO)
juntas_iniciais = None

try:
    try:
        robot.set_arm_max_velocity(VELOCIDADE)
    except Exception as e:
        print("Aviso: velocidade nao limitada:", e)

    robot.calibrate_auto()
    juntas_iniciais = robot.get_joints()
    robot.update_tool()

    # 1. Modo
    modo = ""
    while modo not in ("contato", "ar"):
        modo = perguntar("\n1. MODO: digite 'contato' ou 'ar': ")

    # 2. Altura de partida
    print("\n2. ALTURA DE PARTIDA")
    while True:
        r = perguntar(f"Altura de partida em mm (Enter = {Z_INICIAL*1000:.0f} mm): ")
        try:
            z_partida = float(r) / 1000 if r else Z_INICIAL
            break
        except ValueError:
            print("Valor invalido, digite so o numero em mm")

    # 3. Garra aberta, ajuste e fechamento
    print("\n3. AJUSTE COM A GARRA ABERTA")
    robot.open_gripper()
    perguntar(f"O robo vai para z = {z_partida*1000:.0f} mm acima do centro. "
              "Confira o caminho e aperte Enter: ")
    robot.move_pose(pose(X0, Y0, z_partida))
    print("Coloque a caneta entre as garras abertas, ponta para baixo, apoiada na superficie.")
    z = ajustar_altura(robot, X0, Y0, z_partida,
                       "Desca o braco ate a altura em que a caneta deve ser presa.")
    perguntar("Segure a caneta com a ponta encostada e aperte Enter para fechar a garra: ")
    robot.close_gripper()
    time.sleep(1)
    z_garra = z
    print(f"Ponto de retorno salvo: x={X0*1000:.0f} mm, y={Y0*1000:.0f} mm, z={z_garra*1000:.1f} mm")
    linear(robot, X0, Y0, z + SUBIDA)

    # 4. Ajuste fino nas duas pontas
    print("\n4. AJUSTE FINO NAS DUAS PONTAS DA INCISAO")
    z_ini, z_fim = ajustar_pontas(robot, z + SUBIDA)

    # 5. Menu em loop
    sutura = 0
    while True:
        print("\n" + "=" * 60)
        r = perguntar("Enter = executar sutura | 'a' = reajustar alturas | 'f' = finalizar: ")
        if r == "f":
            break
        if r == "a":
            linear(robot, X0, Y0, z_garra + SUBIDA)
            z_ini, z_fim = ajustar_pontas(robot, z_ini + SUBIDA)
            continue
        linear(robot, X0, Y0, z_garra + SUBIDA)

        def z_contato(y):
            if PLANO == "horizontal":
                return (z_ini + z_fim) / 2
            t = (y - Y_INI) / (Y_FIM - Y_INI)
            return z_ini + t * (z_fim - z_ini)

        medidas = []

        def desenhar(x, y, nome, offset=0.0):
            zp = z_desenho(y) + offset
            linear(robot, x, y, zp)
            if MEDIR_Z:
                time.sleep(0.3)
                zr = robot.get_pose().z
                medidas.append((nome, zp, zr))

        def z_desenho(y):
            return z_contato(y) - PRESSAO if modo == "contato" else z_contato(y) + ALTURA_AR

        def z_alto(y):
            return z_contato(y) + SUBIDA

        sutura += 1
        print(f"Sutura {sutura}: incisao")
        linear(robot, X0, Y_INI, z_alto(Y_INI))
        desenhar(X0, Y_INI, "incisao inicio")
        desenhar(X0, Y_FIM, "incisao fim")
        linear(robot, X0, Y_FIM, z_alto(Y_FIM))

        print(f"Sutura {sutura}: zigue-zague")
        n_seg = 2 * N_PONTOS
        pts = []
        for i in range(n_seg + 1):
            y = Y_INI + i * COMPRIMENTO / n_seg
            x = X0 + (AMPLITUDE if i % 2 else -AMPLITUDE)
            pts.append((x, y))
        linear(robot, pts[0][0], pts[0][1], z_alto(pts[0][1]))
        for k, (x, y) in enumerate(pts):
            desenhar(x, y, f"zigue-zague {k}", OFFSET_ZIGZAG)
        linear(robot, pts[-1][0], pts[-1][1], z_alto(pts[-1][1]))

        if MEDIR_Z and medidas:
            print(f"{'ponto':>16} {'pedido':>9} {'real':>9} {'dif':>7}  (mm)")
            for nome, zp, zr in medidas:
                print(f"{nome:>16} {zp*1000:9.2f} {zr*1000:9.2f} {(zr-zp)*1000:+7.2f}")
            inc = [zr - zp for n, zp, zr in medidas if n.startswith("incisao")]
            zig = [zr - zp for n, zp, zr in medidas if n.startswith("zigue")]
            if inc and zig:
                print(f"Diferenca media: incisao {sum(inc)/len(inc)*1000:+.2f} mm, "
                      f"zigue-zague {sum(zig)/len(zig)*1000:+.2f} mm")

        z_seguro = max(z_alto(Y_INI), z_alto(Y_FIM), z_garra + SUBIDA)
        z_retorno = z_garra + RETORNO_ACIMA
        print(f"Sutura {sutura}: voltando ao ponto da garra (z = {z_retorno*1000:.1f} mm)")
        linear(robot, pts[-1][0], pts[-1][1], z_seguro)
        linear(robot, X0, Y0, z_seguro)
        linear(robot, X0, Y0, z_retorno)

    # 6. Finalizacao
    perguntar("\n6. Enter para voltar a posicao inicial: ")
    linear(robot, X0, Y0, z_garra + SUBIDA)
    linear(robot, X0, Y0, z_partida)
    robot.move_joints(juntas_iniciais)
    perguntar("Segure a caneta e aperte Enter para abrir a garra: ")
    robot.open_gripper()

except KeyboardInterrupt:
    print("\nInterrompido pelo usuario. Levantando a caneta...")
    try:
        robot.move_pose(pose(X0, Y0, Z_INICIAL))
    except Exception:
        pass
except Exception as e:
    print("\nERRO:", type(e).__name__, e)
    print("Copie esta mensagem completa para analise.")
finally:
    robot.close_connection()
    print("Conexao encerrada")