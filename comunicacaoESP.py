import serial
import time
import struct
import numpy as np
import matplotlib.pyplot as plt
import os
from datetime import datetime

# =============================================================================
# CONFIGURAÇÕES DO USUÁRIO
# =============================================================================
plt.close('all')
# Configuração da Serial
SERIAL_PORT = 'COM7'      # Altere para a porta correta do seu ESP32
BAUD_RATE = 921600        # Deve ser igual ao do firmware
SAMPLE_DURATION = 10      # Duração da aquisição (segundos)
SAMPLES_PER_SECOND = 1000 # Frequência de amostragem (Hz)

# Configuração de Hardware / Conversão
ADC_MAX_BIT = 4095.0      # Resolução do ADC (12-bit)
VOLTAGE_MAX_VAL = 2.0     # Tensão correspondente ao ADC máximo
ENCODER_PPR = 1000.0      # Pulsos Físicos por Revolução do Encoder
ENCODER_MODE = 4.0        # 4 para Quadratura (conta bordas de A e B), 1 para pulso simples

# Estrutura Binária (8 bytes): <L (uint32 Time), <H (uint16 ADC), <h (int16 EncDiff)
DATA_FORMAT = '<L H h'
SAMPLE_SIZE = struct.calcsize(DATA_FORMAT)



counts_per_revolution_total_global = 0
rpm_real_global = []
encoder_diff_global = []


# =============================================================================
# SCRIPT DE AQUISIÇÃO
# =============================================================================

def acquire_data():
    """Conecta ao ESP32, recebe stream binário e converte para grandezas físicas."""
    
    # --- 1. Definição do Diretório de Saída ---
    DEFAULT_FOLDER = r'C:\Users\rdchi\Documents\Mestrado\codigos\dadosAquisitados\2026.02.03'
    
    print(r"\n--- Configuração de Arquivo ---")
    output_folder = input(f"Pasta de salvamento [Enter para '{DEFAULT_FOLDER}']: ").strip() or DEFAULT_FOLDER
    output_folder = os.path.normpath(output_folder)
    
    try:
        os.makedirs(output_folder, exist_ok=True)
        print(f"Diretório definido: {output_folder}")
    except OSError as e:
        print(f"Erro ao criar pasta: {e}. Usando diretório atual.")
        output_folder = os.getcwd()

    # --- 2. Conexão Serial ---
    print(r"\n--- Iniciando Conexão ---")
    print(f"Abrindo {SERIAL_PORT} @ {BAUD_RATE}...")
    
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        ser.flushInput()
        ser.flushOutput()
        time.sleep(2) # Aguarda reset do ESP32
        ser.read_all()
        print("Porta aberta com sucesso.")

    except serial.SerialException as e:
        print(f"ERRO CRÍTICO: Não foi possível abrir a porta serial. Verifique se ela não está em uso.\nDetalhes: {e}")
        return

    # --- 3. Handshake Inicial ---
    command = f"INICIAR,{SAMPLE_DURATION}\n"
    ser.write(command.encode('utf-8'))
    print(f"Comando enviado: {command.strip()}")
    
    ser.timeout = 5.0
    start_confirmed = False
    while True:
        line = ser.readline()
        if not line: break
        decoded = line.decode('utf-8', errors='ignore').strip()
        if decoded.startswith("OK:"):
            print(f"ESP32 Confirmou: {decoded}")
            start_confirmed = True
            break
            
    if not start_confirmed:
        print("ERRO: ESP32 não respondeu ao comando de início.")
        ser.close()
        return

    # --- 4. Loop de Leitura Binária ---
    ser.timeout = 0.1
    total_samples = SAMPLE_DURATION * SAMPLES_PER_SECOND
    total_bytes_expected = total_samples * SAMPLE_SIZE
    
    print(r"\n--- Aquisitando Dados ---")
    print(f"Amostras esperadas: {total_samples}")
    print(f"Bytes esperados: {total_bytes_expected}")
    
    raw_data_buffer = bytearray()
    last_ui_update = time.time()
    
    while len(raw_data_buffer) < total_bytes_expected:
        try:
            chunk = ser.read(total_bytes_expected - len(raw_data_buffer))
            if chunk:
                raw_data_buffer.extend(chunk)
            
            if time.time() - last_ui_update > 0.5:
                pct = (len(raw_data_buffer) / total_bytes_expected) * 100
                print(f"Progresso: {pct:.1f}% ({len(raw_data_buffer)} bytes)", end='\r')
                last_ui_update = time.time()
                
        except KeyboardInterrupt:
            print("\nAquisição cancelada pelo usuário.")
            break

    print(f"\nAquisição finalizada. Bytes recebidos: {len(raw_data_buffer)}")
    ser.close()

    # --- 5. Processamento e Conversão Matemática ---
    
    remainder = len(raw_data_buffer) % SAMPLE_SIZE
    if remainder != 0:
        print(f"AVISO: Stream dessincronizado. Descartando {remainder} bytes finais.")
        raw_data_buffer = raw_data_buffer[:-remainder]
        
    actual_samples = len(raw_data_buffer) // SAMPLE_SIZE
    
    if actual_samples == 0:
        print("Nenhum dado válido para processar.")
        return

    # Criação do DataFrame NumPy
    data = np.frombuffer(raw_data_buffer, dtype={
        'names': ['timestamp_ms', 'voltage_raw', 'encoder_diff'],
        'formats': ['<u4', '<u2', '<i2']
    })

    voltage_raw = data['voltage_raw']
    encoder_diff = data['encoder_diff']
    time_axis = np.arange(actual_samples) / SAMPLES_PER_SECOND

    # --- FÓRMULAS DE CONVERSÃO ---
    
    # 1. Tensão (V)
    voltage_real = voltage_raw * (VOLTAGE_MAX_VAL / ADC_MAX_BIT)
    row_media = np.mean(voltage_raw)
    
    
    
    global counts_per_revolution_total_global
    global rpm_real_global
    global encoder_diff_global
    
    encoder_diff = encoder_diff.astype(float)

    # 2. Velocidade Angular (RPM)
    # IMPORTANTE: Validamos que o encoder_diff já vem em "dente de serra" (0 a X pulsos)
    # A fórmula converte essa contagem instantânea para RPM
    counts_per_revolution_total = ENCODER_PPR * ENCODER_MODE
    rpm_real = (encoder_diff * float(SAMPLES_PER_SECOND) * 60.0) / counts_per_revolution_total
    
    counts_per_revolution_total_global = counts_per_revolution_total
    rpm_real_global  = rpm_real
    encoder_diff_global = encoder_diff

    # --- 6. Plotagem (3 Gráficos para Validação) ---
    plt.figure(figsize=(12, 10))
    
    tensao_media = np.mean(voltage_real)
    # Gráfico 1: Tensão
    plt.subplot(4, 1, 1)
    plt.plot(time_axis, voltage_real, color='#1f77b4', linewidth=1) 
    plt.title(f'1. Tensão Real (0 - {VOLTAGE_MAX_VAL}V) --- Media = {tensao_media}')
    plt.ylabel('Volts (V)')
    plt.grid(True, linestyle='--', alpha=0.7)
    
    
    plt.subplot(4, 1, 2)
    plt.plot(time_axis, voltage_raw, color='black', linewidth=1) 
    plt.title(f'2. ADC (0 - 4096) --- Media = {row_media}')
    plt.ylabel('bits')
    plt.grid(True, linestyle='--', alpha=0.7)


    # Gráfico 2: Pulsos Brutos (O "Dente de Serra")
    # Esse gráfico serve para confirmar se o encoder está lendo certo antes de converter
    plt.subplot(4, 1, 3)
    plt.plot(time_axis, encoder_diff, color='green', linewidth=1)
    plt.title('2. Leitura Bruta do Encoder (Pulsos por Amostra)')
    plt.ylabel('Pulsos')
    plt.grid(True, linestyle='--', alpha=0.7)

    # Gráfico 3: RPM Calculado
    # Deve ter o mesmo formato do gráfico 2, apenas em outra escala
    plt.subplot(4, 1, 4)
    plt.plot(time_axis, rpm_real, color='#d62728', linewidth=1)
    plt.title(r'3. Velocidade Angular Calculada')
    plt.ylabel('RPM')
    plt.xlabel('Tempo (s)')
    plt.grid(True, linestyle='--', alpha=0.7)

    plt.tight_layout()
    plt.show()

    # --- 7. Salvamento em CSV ---
    timestamp_str = datetime.now().strftime("%Y-%m-%d_%Hh%Mmin%Ssec")
    filename = f"dados_físicos_{timestamp_str}.csv"
    full_path = os.path.join(output_folder, filename)

    print(f"\n--- Salvando Dados ---")
    header = "Tempo_s,Tensao_V,Velocidade_RPM,ADC_Bruto,Encoder_Delta"
    final_data = np.column_stack((time_axis, voltage_real, rpm_real, voltage_raw, encoder_diff))
    
    np.savetxt(full_path, final_data, delimiter=',', header=header, comments='', fmt='%.4f')
    
    print(f"Arquivo salvo com sucesso em:\n-> {full_path}")

if __name__ == "__main__":
    acquire_data()