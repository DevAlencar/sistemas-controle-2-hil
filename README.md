# Sistemas de Controle II — Controle digital com HIL via serial (Arduino Uno + Python)

Projeto da disciplina Sistemas de Controle II (Univasf).
Integrantes: Arthur Alencar, Cauã Tavares e José Victor.

- **Planta:** `Gp(s) = 1/(s(s+1))`, simulada em Python no computador (Hardware-in-the-Loop).
- **Especificações:** sobressinal ≤ 16,3 % e tempo de pico `Tp = 1 s` (degrau unitário).
- **Controlador:** avanço de fase por emulação (Tustin) com aproximante de Padé [0/1] do ZOH, `Ts = 0,05 s`,
  embarcado em Arduino Uno com temporização por interrupção do Timer1:

  `u[k] = 0,818602·u[k−1] + 12,376716·e[k] − 11,772974·e[k−1]`

| Métrica | Especificação | Simulação ideal | HIL (Arduino) |
|---|---|---|---|
| Mp | ≤ 16,3 % | 16,29 % | 16,29 % |
| Tp | 1 s | 1,00 s | 1,00 s |
| Tr (10–90 %) | — | 0,452 s | 0,452 s |
| T_acom (±2 %) | — | 2,25 s | 2,25 s |
| e_ss | — | ≈ 0 | ≈ 0 |

## Demonstração

Vídeo do sistema operando em tempo real (controlador no Arduino Uno, planta e monitor em Python),
com mudanças de referência e perturbação de entrada: [`video/demonstracao_hil.mp4`](video/demonstracao_hil.mp4).

Link para o video no drive: [https://drive.google.com/file/d/1uU0eSuSYtJBc8Cc8jkltMOeHFyjiw8tK/view?usp=sharing](https://drive.google.com/file/d/1g1NnLSoh5G_wzO0cUsP5bjYkXbZtCBYf/view?usp=sharing)

## Estrutura

- `Relatorio_SistemasControleII_HIL.pdf` — relatório técnico final
- `relatorio/` — fonte LaTeX (template [caecom/template-tcc-latex-univasf](https://github.com/caecom/template-tcc-latex-univasf)); compilar com `bash build.sh` (requer `-shell-escape`/minted)
- `codigo/python/` — projeto, simulação, planta HIL + monitor em tempo real, comparação
- `codigo/firmware/hil_controlador/` — firmware do Arduino Uno
- `codigo/dados/` — registros (CSV) dos ensaios e métricas (JSON)
- `video/demonstracao_hil.mp4` — vídeo de demonstração

Instruções de execução em [`codigo/README.md`](codigo/README.md).
