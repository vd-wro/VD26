from pyb import UART, LED
import sensor, image, time, mjpeg

# Variables para el cálculo del umbral parabólico OG 119 * 0.40
y_threshold_og = 119 * 0.7
y_threshold_wide = ((119 * 0.65) // 1.4) + ((119 - (119 // 1.4)) / 2)  # 72

y_threshold = y_threshold_wide

# ====================== CONFIGURACIÓN DE PERIFÉRICOS ======================
uart = UART(3, 115200)
red_led = LED(1)
green_led = LED(2)

# ====================== CONFIGURACIÓN DE LA CÁMARA ======================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)  # Resolución: 160x120

# Bloqueo de parámetros de la cámara
sensor.set_auto_gain(False, gain_db=19)
sensor.set_auto_whitebal(False, rgb_gain_db=[62.0, 60.0, 62.0])
sensor.set_auto_exposure(False, exposure_us=8333)  # 8333 para 60 hz, 10000 para 50 hz
sensor.skip_frames(time=2000)

clock = time.clock()

box_red_color = (255, 0, 0)
box_green_color = (0, 255, 0)
box_alt_color = (0, 0, 200)  # Rectángulo cuando size != "normal"

cross_red_color = (255, 0, 0)
cross_green_color = (0, 255, 0)

text_red_color = (255, 0, 0)
text_green_color = (0, 255, 0)
hud_text_color = (0, 0, 255)  # Texto de altura corregida en esquina superior izquierda

y_line_color = (50, 50, 50)
section_line_color = (50, 50, 50)
wide_zone_box_color = (0, 0, 255)

rec = True
draw = False

# ====================== CONFIGURACIÓN DE GRABACIÓN (SD) ======================
if rec:
    video_filename = "grabacion_robot.mjpeg"
    video = mjpeg.Mjpeg(video_filename, width=160, height=120)
    TIEMPO_GRABACION_MS = 1 * 60000  # 1 Minuto
    tiempo_inicio = time.ticks_ms()

mode = "wide"  # "wide" o "thin"

# ====================== CONFIGURACIÓN LÓGICA Y COLORES ======================
red_threshold = (0, 68, 36, 127, -3, 127)
green_threshold = (0, 91, -128, -1, -35, 49)

IMAGE_WIDTH = 159
CUSTOMIZED_WIDTH = 125  # 114 Wide Lens

LEFT_SEC_NORMAL = IMAGE_WIDTH // 6
RIGHT_SEC_NORMAL = (6 * IMAGE_WIDTH) // 7
LEFT_SEC_WIDE = (CUSTOMIZED_WIDTH // 6) + ((IMAGE_WIDTH - CUSTOMIZED_WIDTH) // 2)
RIGHT_SEC_WIDE = (((IMAGE_WIDTH - CUSTOMIZED_WIDTH) // 2) + CUSTOMIZED_WIDTH) - (
    CUSTOMIZED_WIDTH - (6 * CUSTOMIZED_WIDTH) // 7
)

if mode == "wide":
    LEFT_SECTION_END_X = LEFT_SEC_WIDE
    RIGHT_SECTION_START_X = RIGHT_SEC_WIDE
else:
    LEFT_SECTION_END_X = LEFT_SEC_NORMAL
    RIGHT_SECTION_START_X = RIGHT_SEC_NORMAL

RED_H_MIN = 0
RED_H_MAX = 7
RED_H_MAX_BRIDGE = 0
RED_H_MIN_BRIDGE = 172

DENSITY_THRESHOLD = 0.60
apply_y_filter = True

uart.write("a")

# ====================== FILTRO ANTI-JITTER (3 FOTOGRAMAS) ======================
state_history = ['C', 'C', 'C']


def update_and_get_filtered_state(new_state):
    state_history.pop(0)
    state_history.append(new_state)

    if state_history.count('R') >= 1 and state_history.count('G') == 0:
        return 'R'
    elif state_history.count('G') >= 1 and state_history.count('R') == 0:
        return 'G'
    elif state_history.count('R') >= 2:
        return 'R'
    elif state_history.count('G') >= 2:
        return 'G'
    else:
        return 'C'


# ====================== CORRECCIÓN DE ALTURA SOLO EN Y ======================
# Referencias de Y en QQVGA (160x120)
Y_FAR = float(y_threshold - 5)  # Lejos del lente (arriba en imagen)
Y_NEAR = 105.0                  # Cerca del lente (abajo en imagen)

# Altura (en píxeles) de un bloque de referencia en Y_FAR (lejos) y Y_NEAR (cerca)
HEIGHT_FAR = 26.0
HEIGHT_NEAR = 55.0


def get_expected_percent_y(y_base):

    denom = Y_NEAR - Y_FAR

    ty = (y_base - Y_FAR) / denom
    if ty < 0.0:
        ty = 0.0
    elif ty > 1.2:
        ty = 1.2

    return ty


def lens_correction(raw_height, y_base):
    expected_h_percent = get_expected_percent_y(y_base)
    if expected_h_percent <= 0.0001:
        return raw_height
    return raw_height / (1 + (expected_h_percent*(HEIGHT_NEAR/HEIGHT_FAR)))


def is_true_red(img, blob):
    r, g, b = img.get_pixel(blob.cx(), blob.cy())
    r_n, g_n, b_n = r / 255.0, g / 255.0, b / 255.0
    mx = max(r_n, g_n, b_n)
    mn = min(r_n, g_n, b_n)
    df = mx - mn
    if mx == mn:
        h = 0
    elif mx == r_n:
        h = (60 * ((g_n - b_n) / df) + 360) % 360
    elif mx == g_n:
        h = (60 * ((b_n - r_n) / df) + 120) % 360
    elif mx == b_n:
        h = (60 * ((r_n - g_n) / df) + 240) % 360
    h_scaled = int(h / 2)
    return (h_scaled <= RED_H_MAX) or (h_scaled >= RED_H_MIN_BRIDGE)


# ====================== BUCLE PRINCIPAL ======================
while True:
    clock.tick()

    if uart.any():
        data = uart.read()
        if data:
            if b'P' in data:
                apply_y_filter = False
            elif b'N' in data:
                apply_y_filter = True

    if rec:
        tiempo_transcurrido = time.ticks_diff(time.ticks_ms(), tiempo_inicio)
        if tiempo_transcurrido >= TIEMPO_GRABACION_MS:
            video.close()
            red_led.on()
            green_led.on()
            print("¡Tiempo cumplido! Video guardado con éxito de forma segura.")
            while True:
                time.sleep_ms(1000)

    img = sensor.snapshot()

    red_blobs = img.find_blobs([red_threshold], pixels_threshold=80, area_threshold=125)
    green_blobs = img.find_blobs([green_threshold], pixels_threshold=80, area_threshold=125)

    candidates = []

    for blob in red_blobs:
        if blob.density() >= DENSITY_THRESHOLD:
            if is_true_red(img, blob):
                if not apply_y_filter or (blob.y() + blob.h() - 1) > y_threshold:
                    if mode == "wide" and blob.cx() < (159 - ((159-CUSTOMIZED_WIDTH)//2)) and blob.cx() > ((159-CUSTOMIZED_WIDTH)//2):
                        candidates.append(("R", blob))
                    elif mode == "thin":
                        candidates.append(("R", blob))

    for blob in green_blobs:
        if blob.density() >= DENSITY_THRESHOLD:
            if not apply_y_filter or (blob.y() + blob.h() - 1) > y_threshold:
                if mode == "wide" and blob.cx() > 22 and blob.cx() < (159 - ((159-CUSTOMIZED_WIDTH)//2)):
                    candidates.append(("G", blob))
                elif mode == "thin":
                    candidates.append(("G", blob))

    raw_state = 'C'
    active_blob = None
    active_color = None
    ratio = 0.0
    size = "normal"

    if len(candidates) > 0:
        color, blob = max(candidates, key=lambda item: item[1].pixels())
        cx, cy = blob.cx(), blob.cy()

        # Umbrales en altura corregida (ajusta según tus valores reales en px)
        if color == "R":
            THRESHOLD_LOW = 13.0
            THRESHOLD_HIGH = 23.0
        elif color == "G":
            THRESHOLD_LOW = 13.0
            THRESHOLD_HIGH = 23.0

        if blob.h() > 0:
            ratio = lens_correction(float(blob.h()), (blob.y() + blob.h() - 1))

        if ratio < THRESHOLD_LOW:
            size = "bajo"
        elif ratio > THRESHOLD_HIGH:
            size = "alto"
        else:
            size = "normal"

        if color == "R":
            if size == "normal" and cx < LEFT_SECTION_END_X:
                raw_state = 'C'
            elif size == "normal":
                raw_state = 'R'
                active_blob = blob
                active_color = "R"
            elif size != "normal" and cx > RIGHT_SECTION_START_X:
                raw_state = 'C'
            elif size != "normal":
                raw_state = 'G'
                active_blob = blob
                active_color = "G"
        elif color == "G":
            if size == "normal" and cx > RIGHT_SECTION_START_X:
                raw_state = 'C'
            elif size == "normal":
                raw_state = 'G'
                active_blob = blob
                active_color = "G"
            elif size != "normal" and cx < LEFT_SECTION_END_X:
                raw_state = 'C'
            elif size != "normal":
                raw_state = 'R'
                active_blob = blob
                active_color = "R"

    current_state = update_and_get_filtered_state(raw_state)

    red_led.off()
    green_led.off()

    if current_state == 'R' and active_blob:
        red_led.on()
        if size == "normal":
            img.draw_rectangle(active_blob.rect(), color=box_red_color)
        else:
            img.draw_rectangle(active_blob.rect(), color=box_alt_color)
        img.draw_cross(active_blob.cx(), (active_blob.y() + active_blob.h() - 1), color=cross_red_color)
        img.draw_string(active_blob.x(), active_blob.y(), 'R', color=text_red_color)
        img.draw_string(2, 2, f"{ratio:.1f}", color=hud_text_color, scale=1)
    elif current_state == 'G' and active_blob:
        green_led.on()
        if size == "normal":
            img.draw_rectangle(active_blob.rect(), color=box_green_color)
        else:
            img.draw_rectangle(active_blob.rect(), color=box_alt_color)
        img.draw_cross(active_blob.cx(), (active_blob.y() + active_blob.h() - 1), color=cross_green_color)
        img.draw_string(active_blob.x(), active_blob.y(), 'G', color=text_green_color)
        img.draw_string(2, 2, f"{ratio:.1f}", color=hud_text_color, scale=1)

    if draw:
        img.draw_line(0, int(y_threshold), 159, int(y_threshold), color=y_line_color, alpha=128)
        img.draw_line(LEFT_SECTION_END_X, 0, LEFT_SECTION_END_X, 119, color=section_line_color, alpha=128)
        img.draw_line(RIGHT_SECTION_START_X, 0, RIGHT_SECTION_START_X, 119, color=section_line_color, alpha=128)
        if mode == "wide":
            img.draw_rectangle(((159-CUSTOMIZED_WIDTH)//2), 17, CUSTOMIZED_WIDTH, 85, color=wide_zone_box_color, thickness=1, alpha=128)

    img.draw_string(2, 12, f"{current_state}", color=hud_text_color, scale=1)
    uart.write("{}\n".format(current_state))

    if rec:
        video.add_frame(img, quality=70)

    #print("state_history:", state_history, "| state:", current_state)
