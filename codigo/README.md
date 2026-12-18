# Projeto Sistemas de Controle II — HIL via serial

Planta `Gp(s) = 1/(s(s+1))`, controlador de avanço por emulação Tustin (Ts = 0,05 s),
embarcado em Arduino Uno; planta simulada em Python (Hardware-in-the-Loop).

```bash
python -m venv .venv && .venv/bin/pip install -r requirements.txt
cd python
python etapa1_2_projeto_simulacao.py          # Etapas 1 e 2 + gera controller_params.h

# Ensaio extra (Seção 6.3): variante do firmware cujo estado u[k-1] guarda o u SATURADO
arduino-cli compile --fqbn arduino:avr:uno \
    --build-property "compiler.cpp.extra_flags=-DESTADO_SATURADO=1" ../firmware/hil_controlador
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno ../firmware/hil_controlador
python hil_planta.py --duracao 44 --perfil "0:1,8:2,16:-0.5" --perturbacao "24:36:3" \
       --sem-grafico --csv hil_setpoint_perturbacao_estado_saturado.csv

# Versão final do firmware (estado guarda u NÃO saturado; ESTADO_SATURADO = 0 por padrão)
arduino-cli compile --fqbn arduino:avr:uno ../firmware/hil_controlador
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno ../firmware/hil_controlador
python hil_planta.py --duracao 8 --perfil "0:1" --sem-grafico --csv hil_degrau.csv
python hil_planta.py --duracao 44 --perfil "0:1,8:2,16:-0.5" --perturbacao "24:36:3" \
       --sem-grafico --csv hil_setpoint_perturbacao.csv
python etapa3_comparacao.py                   # figuras da Etapa 3 + metricas_hil.json
python hil_planta.py                          # modo interativo (vídeo de demonstração)
```

Teclas no modo interativo (clique na janela antes): ↑/↓ ou +/- referência ±0,5 · `d` liga/desliga perturbação · `s` salva CSV · `q` sai.

Obs.:
- `arduino-cli upload` grava o último binário compilado do sketch; por isso, compile
  sempre a versão desejada imediatamente antes do upload.
- Cada ensaio grava, além do CSV, um `<nome>_stats.json` (amostras, erros de quadro no PC,
  tempo de resposta `U`→`Y`, saturações, atrasos, *overruns* e latência), lido por
  `etapa3_comparacao.py`.
- `dados/hil_setpoint_perturbacao_estado_saturado.csv` vem da variante `ESTADO_SATURADO=1`,
  usada apenas na comparação da Seção 6.3.
