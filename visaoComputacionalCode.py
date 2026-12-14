import json
import math
import time

import cv2
import numpy as np
import serial

from calibrar_camera import carregar_calibracao, pixel_para_mm

# =====================================================
# 1. CONFIGURACOES
# =====================================================

CAMERA_ID = "http://192.168.1.8:8080/video"

LARGURA = 1280
ALTURA = 720

AREA_MINIMA = 800
Z_ALVO = 0

# Estabilidade / tempo parado
TEMPO_PARADO_MINIMO = 2.0  # segundos parado para enviar
TOLERANCIA_MM = 5.0         # variacao maxima (mm) para considerar parado
DISTANCIA_ASSOCIACAO_MM = 45.0  # distancia maxima para ligar ao mesmo objeto entre frames
TEMPO_PERDA_OBJETO = 0.8    # segundos sem ver o objeto para remover do rastreio

# Comunicacao serial
PORTA_SERIAL = "COM3"  # Altere para a porta do ESP32
BAUDRATE = 115200

INTERVALO_LOG = 1.0  # apenas para exibir resumo no terminal

# -----------------------------------------------------
# Realce de contraste (CLAHE no canal L do espaco LAB)
# -----------------------------------------------------
CLAHE_LIMITE = 3.0          # maior = mais contraste (2.0 a 4.0 costuma ser bom)
CLAHE_GRADE = (8, 8)        # tamanho dos blocos de equalizacao
_clahe = cv2.createCLAHE(clipLimit=CLAHE_LIMITE, tileGridSize=CLAHE_GRADE)

# -----------------------------------------------------
# Criterios de "cor pura" aplicados em cada objeto
# -----------------------------------------------------
# Saturacao media minima (0-255) dentro do objeto.
# Azul fica "lavado" com luz forte (S ~110), entao aceita menos;
# a dominancia do canal B garante que continua sendo azul de verdade.
SATURACAO_MEDIA_MIN = {
    "R": 130,
    "G": 150,
    "B": 85,
}
# Brilho medio minimo (0-255): rejeita objetos muito escuros.
# Verde aceita tons bem mais escuros (verde-escuro / verde-bandeira).
BRILHO_MEDIO_MIN = {
    "R": 70,
    "G": 35,
    "B": 70,
}
# Quanto o canal dominante deve superar cada um dos outros canais (0-255).
# O verde escuro real puxa para o azul, entao a margem G-B e pequena,
# mas a margem G-R continua alta para nao aceitar amarelo/oliva.
MARGEM_DOMINANCIA = {
    "R": {"G": 45, "B": 45},
    "G": {"R": 45, "B": 8},
    "B": {"R": 45, "G": 45},
}
SOLIDEZ_MINIMA = 0.85       # area / area do casco convexo: rejeita manchas irregulares
PUREZA_MINIMA = 0.75        # fracao dos pixels do objeto que realmente estao na faixa de cor

# Intervalos HSV (mais estreitos e com saturacao minima alta)
CORES = {
    "R": [
        (np.array([0, 130, 70]), np.array([9, 255, 255])),
        (np.array([171, 130, 70]), np.array([179, 255, 255])),
    ],
    "G": [
        (np.array([40, 150, 30]), np.array([95, 255, 255])),
    ],
    "B": [
        (np.array([100, 80, 60]), np.array([126, 255, 255])),
    ],
}

# Indice do canal dominante no formato BGR do OpenCV
INDICE_CANAL = {
    "R": 2,
    "G": 1,
    "B": 0,
}

NOMES = {
    "R": "VERMELHO",
    "G": "VERDE",
    "B": "AZUL",
}

DESENHO = {
    "R": (0, 0, 255),
    "G": (0, 255, 0),
    "B": (255, 0, 0),
}


# =====================================================
# 2. PRE-PROCESSAMENTO E MASCARAS
# =====================================================

def realcar_contraste(frame):
    """Aumenta o contraste sem distorcer a cor: CLAHE so no canal de luminancia."""
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    l = _clahe.apply(l)
    lab = cv2.merge((l, a, b))
    return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


def preparar_imagem(frame_realcado):
    imagem = cv2.GaussianBlur(frame_realcado, (5, 5), 0)
    hsv = cv2.cvtColor(imagem, cv2.COLOR_BGR2HSV)
    return imagem, hsv


def criar_mascara(hsv, intervalos):
    mascara_bruta = np.zeros(hsv.shape[:2], dtype=np.uint8)

    for inferior, superior in intervalos:
        parcial = cv2.inRange(hsv, inferior, superior)
        mascara_bruta = cv2.bitwise_or(mascara_bruta, parcial)

    kernel = np.ones((5, 5), np.uint8)
    mascara = cv2.morphologyEx(mascara_bruta, cv2.MORPH_OPEN, kernel, iterations=2)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel, iterations=2)

    return mascara, mascara_bruta


# =====================================================
# 3. VALIDACAO DE COR PURA
# =====================================================

def cor_e_pura(contorno, cor, bgr, hsv, mascara_bruta):
    """
    Confere se o objeto e claramente R, G ou B.
    Retorna (aprovado, motivo).
    """
    area = cv2.contourArea(contorno)

    # Solidez: objetos reais tem forma "cheia"; ruido tem forma irregular
    casco = cv2.convexHull(contorno)
    area_casco = cv2.contourArea(casco)
    if area_casco == 0 or (area / area_casco) < SOLIDEZ_MINIMA:
        return False, "forma irregular"

    # Mascara apenas do objeto, recortada no retangulo envolvente
    x, y, w, h = cv2.boundingRect(contorno)
    mascara_obj = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(mascara_obj, [contorno], -1, 255, -1, offset=(-x, -y))
    total = cv2.countNonZero(mascara_obj)
    if total == 0:
        return False, "vazio"

    roi_bgr = bgr[y:y + h, x:x + w]
    roi_hsv = hsv[y:y + h, x:x + w]
    roi_bruta = mascara_bruta[y:y + h, x:x + w]

    # Pureza: quantos pixels do objeto estao de fato na faixa de cor
    dentro = cv2.countNonZero(cv2.bitwise_and(roi_bruta, mascara_obj))
    if dentro / total < PUREZA_MINIMA:
        return False, "cor misturada"

    # Saturacao e brilho medios
    _, s_media, v_media, _ = cv2.mean(roi_hsv, mask=mascara_obj)
    if s_media < SATURACAO_MEDIA_MIN[cor]:
        return False, "pouco saturado"
    if v_media < BRILHO_MEDIO_MIN[cor]:
        return False, "muito escuro"

    # Dominancia do canal: ex. vermelho precisa ter R bem maior que G e B
    media_bgr = cv2.mean(roi_bgr, mask=mascara_obj)[:3]
    dominante = media_bgr[INDICE_CANAL[cor]]
    for outro, margem in MARGEM_DOMINANCIA[cor].items():
        if dominante - media_bgr[INDICE_CANAL[outro]] < margem:
            return False, "canal nao dominante"

    return True, "ok"


# =====================================================
# 4. DETECCAO DOS OBJETOS
# =====================================================

def detectar_objetos(frame_realcado, H, mostrar_mascaras=False):
    bgr, hsv = preparar_imagem(frame_realcado)
    deteccoes = []
    mascaras_debug = {}

    for cor, intervalos in CORES.items():
        mascara, mascara_bruta = criar_mascara(hsv, intervalos)
        if mostrar_mascaras:
            mascaras_debug[cor] = mascara

        contornos, _ = cv2.findContours(
            mascara,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        for contorno in contornos:
            area = cv2.contourArea(contorno)
            if area < AREA_MINIMA:
                continue

            aprovado, _motivo = cor_e_pura(contorno, cor, bgr, hsv, mascara_bruta)
            if not aprovado:
                continue

            momentos = cv2.moments(contorno)
            if momentos["m00"] == 0:
                continue

            cx = int(momentos["m10"] / momentos["m00"])
            cy = int(momentos["m01"] / momentos["m00"])

            x_mm, y_mm = pixel_para_mm(H, cx, cy)

            objeto = {
                "cor": cor,
                "cx": cx,
                "cy": cy,
                "x_mm": round(x_mm, 2),
                "y_mm": round(y_mm, 2),
                "contorno": contorno,
            }
            deteccoes.append(objeto)

    deteccoes.sort(key=lambda obj: obj["x_mm"])
    return deteccoes, mascaras_debug


# =====================================================
# 5. RASTREAMENTO E CONTROLE DE TEMPO PARADO
# =====================================================

def distancia_2d(x1, y1, x2, y2):
    return math.hypot(x1 - x2, y1 - y2)


def atualizar_rastreamento(rastreados, deteccoes, agora):
    """
    Atualiza o estado de cada objeto:
    - ref_x, ref_y: posicao de referencia usada para checar se mexeu
    - inicio_parado: timestamp de quando comecou a ficar parado nessa posicao
    - enviado: se ja enviou o comando serial para esta posicao parada
    """
    usados_ids = set()
    prontos_para_enviar = []

    for det in deteccoes:
        cor = det["cor"]
        x = det["x_mm"]
        y = det["y_mm"]

        melhor_id = None
        menor_dist = DISTANCIA_ASSOCIACAO_MM

        for track_id, tr in rastreados.items():
            if track_id in usados_ids or tr["cor"] != cor:
                continue
            d = distancia_2d(x, y, tr["x_mm"], tr["y_mm"])
            if d < menor_dist:
                menor_dist = d
                melhor_id = track_id

        if melhor_id is None:
            # Novo objeto visto
            novo_id = (max(rastreados.keys()) + 1) if rastreados else 1
            rastreados[novo_id] = {
                "id": novo_id,
                "cor": cor,
                "x_mm": x,
                "y_mm": y,
                "cx": det["cx"],
                "cy": det["cy"],
                "ref_x": x,
                "ref_y": y,
                "inicio_parado": agora,
                "ultimo_visto": agora,
                "enviado": False,
                "contorno": det["contorno"],
            }
            usados_ids.add(novo_id)
        else:
            tr = rastreados[melhor_id]
            tr["x_mm"] = x
            tr["y_mm"] = y
            tr["cx"] = det["cx"]
            tr["cy"] = det["cy"]
            tr["ultimo_visto"] = agora
            tr["contorno"] = det["contorno"]
            usados_ids.add(melhor_id)

            deslocamento = distancia_2d(x, y, tr["ref_x"], tr["ref_y"])
            if deslocamento > TOLERANCIA_MM:
                # Objeto mexeu: reinicia contagem de parado e libera novo envio
                tr["ref_x"] = x
                tr["ref_y"] = y
                tr["inicio_parado"] = agora
                tr["enviado"] = False
            else:
                tempo_parado = agora - tr["inicio_parado"]
                if tempo_parado >= TEMPO_PARADO_MINIMO and not tr["enviado"]:
                    tr["enviado"] = True
                    prontos_para_enviar.append({
                        "cor": tr["cor"],
                        "x_mm": tr["x_mm"],
                        "y_mm": tr["y_mm"],
                        "tempo_parado": tempo_parado,
                    })

    # Remove objetos que sumiram ha mais de TEMPO_PERDA_OBJETO segundos
    ids_expirados = [
        tid for tid, tr in rastreados.items()
        if (agora - tr["ultimo_visto"]) > TEMPO_PERDA_OBJETO
    ]
    for tid in ids_expirados:
        del rastreados[tid]

    return prontos_para_enviar


def desenhar_deteccoes(frame, rastreados, agora):
    for tr in rastreados.values():
        cor = tr["cor"]
        cx, cy = tr["cx"], tr["cy"]
        tempo_parado = agora - tr["inicio_parado"]
        status = "ENVIADO" if tr["enviado"] else f"{tempo_parado:.1f}s/{TEMPO_PARADO_MINIMO:.1f}s"

        cv2.drawContours(frame, [tr["contorno"]], -1, DESENHO[cor], 2)
        cv2.circle(frame, (cx, cy), 5, (255, 255, 255), -1)

        texto = f"{NOMES[cor]} ({tr['x_mm']:.1f}, {tr['y_mm']:.1f}) [{status}]"
        cv2.putText(
            frame,
            texto,
            (cx, max(cy - 15, 20)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            DESENHO[cor],
            2,
        )


def mostrar_janela_mascaras(mascaras_debug):
    """Mostra as tres mascaras lado a lado (reduzidas) para ajustar os limites."""
    paineis = []
    for cor in ("R", "G", "B"):
        m = mascaras_debug.get(cor)
        if m is None:
            continue
        m = cv2.resize(m, (m.shape[1] // 3, m.shape[0] // 3))
        m = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
        cv2.putText(m, NOMES[cor], (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, DESENHO[cor], 2)
        paineis.append(m)
    if paineis:
        cv2.imshow("Mascaras (R | G | B)", np.hstack(paineis))


# =====================================================
# 6. ENVIO SERIAL
# =====================================================

def enviar_serial(objetos_prontos, conexao):
    for objeto in objetos_prontos:
        x = objeto["x_mm"]
        y = objeto["y_mm"]
        cor = objeto["cor"]

        mensagem = f"{x:.2f} {y:.2f} {Z_ALVO} {cor}\n"
        conexao.write(mensagem.encode("utf-8"))
        print(f"SERIAL (parado {objeto['tempo_parado']:.2f}s) -> {mensagem.strip()}")


# =====================================================
# 7. PROGRAMA PRINCIPAL
# =====================================================

def main():
    try:
        H = carregar_calibracao()
        print("Calibracao carregada!")
    except (FileNotFoundError, OSError, ValueError, json.JSONDecodeError) as erro:
        print(f"ERRO na calibracao: {erro}")
        return

    try:
        conexao = serial.Serial(PORTA_SERIAL, BAUDRATE, timeout=1)
        time.sleep(2)
        conexao.reset_input_buffer()
        print(f"Serial conectada: {PORTA_SERIAL}")
    except serial.SerialException as erro:
        print(f"ERRO na comunicacao serial: {erro}")
        return

    camera = cv2.VideoCapture(CAMERA_ID)
    if not camera.isOpened():
        print("ERRO: Nao foi possivel abrir a webcam.")
        conexao.close()
        return

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, LARGURA)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, ALTURA)

    print("\n================================")
    print(" DETECTOR DE CORES - VERSAO 8")
    print("================================")
    print(f"Envia apos {TEMPO_PARADO_MINIMO:.1f}s parado (tolerancia {TOLERANCIA_MM:.1f} mm)")
    print("Pressione M para mostrar/ocultar as mascaras.")
    print("Pressione ESC para encerrar.")

    rastreados = {}
    ultimo_log = 0.0
    mostrar_mascaras = False

    while True:
        sucesso, frame = camera.read()
        if not sucesso or frame is None:
            print("Erro na captura da imagem.")
            break

        agora = time.time()
        frame_realcado = realcar_contraste(frame)
        deteccoes, mascaras_debug = detectar_objetos(frame_realcado, H, mostrar_mascaras)
        prontos = atualizar_rastreamento(rastreados, deteccoes, agora)

        if prontos:
            //enviar_serial(prontos, conexao)

        desenhar_deteccoes(frame_realcado, rastreados, agora)

        cv2.putText(
            frame_realcado,
            f"Objetos detectados: {len(rastreados)}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (0, 0, 0),
            2,
        )

        if agora - ultimo_log >= INTERVALO_LOG:
            resumo = [
                {
                    "cor": tr["cor"],
                    "x_mm": tr["x_mm"],
                    "y_mm": tr["y_mm"],
                    "parado_s": round(agora - tr["inicio_parado"], 2),
                    "enviado": tr["enviado"],
                }
                for tr in rastreados.values()
            ]
            print("\n========== ESTADO ==========")
            print(json.dumps(resumo, indent=4, ensure_ascii=False))
            ultimo_log = agora

        cv2.imshow("Detector de Cores - Versao 8", frame_realcado)
        if mostrar_mascaras:
            mostrar_janela_mascaras(mascaras_debug)

        tecla = cv2.waitKey(1) & 0xFF
        if tecla == 27:
            break
        if tecla in (ord("m"), ord("M")):
            mostrar_mascaras = not mostrar_mascaras
            if not mostrar_mascaras:
                cv2.destroyWindow("Mascaras (R | G | B)")

    camera.release()
    conexao.close()
    cv2.destroyAllWindows()
    print("\nSistema encerrado.")


if __name__ == "__main__":
    main()