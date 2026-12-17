# 🤖 Robô de Sumô Autônomo

Firmware do robô de sumô autônomo desenvolvido no projeto integrador do 2º semestre de Engenharia da Computação (Senac).

## 🔩 Hardware
| Componente | Função |
|---|---|
| Arduino Uno R3 | Controle |
| Ponte H TB6612FNG | Acionamento dos motores |
| 2× Motores N20 12 V | Tração |
| HC-SR04 | Detecção do oponente |
| Sensor infravermelho | Detecção da borda preta da arena |
| Bateria 3S (12,6 V) + LM2596 | Alimentação |

## 🧠 Lógica (máquina de estados)
1. **Espera** os 5 s obrigatórios do início da luta
2. **Busca**: gira até o ultrassônico detectar o oponente a menos de 21 cm
3. **Ataque**: avança com velocidade progressiva conforme se aproxima e trava na potência máxima a 5 cm
4. **Evasão**: ao ver a borda, freia, dá ré e gira 180° de volta ao centro
5. **Desengate**: manobra de ré e giro para sair de travamentos

## ⚙️ Uso
Abra `robo_sumo.ino` na IDE do Arduino, ajuste as constantes da seção **CALIBRAÇÃO** (limiar do sensor IV, velocidades e tempos) e grave no Uno.
