```mermaid
flowchart TD
  A[Inicia conexão Wi-Fi / AP] --> B{Wi-Fi ativo?}
  B -->|Não| F[Retry / Timeout]
  F -->|Tentativas ok| A
  F -->|Excedeu limite| FS[FAILSAFE / ABORT]

  B -->|Sim| C{Agente micro-ROS e link base OK?}
  C -->|Não| G[Reconecta agente / link]
  G -->|Tentativas ok| C
  G -->|Excedeu limite| FS

  C -->|Sim| P{Pré-voo OK?<br/>IMU, bateria, enxame mínimo}
  P -->|Não| FS
  P -->|Sim| D[Arma drone mestre]

  D --> E[Decola / Sobe até altitude alvo]
  E --> H{Atingiu altitude?}
  H -->|Sim| M[Operação: executa MPC global<br/>e publica referências]
  H -->|Não / Timeout| FS

  M --> I{Link base e quorum enxame OK?}
  I -->|Sim| M
  I -->|Perda parcial| K[Modo degradado: buffer local<br/>/ reduz taxa MPC]
  I -->|Perda crítica| J[Contingência: Hold / RTL coordenado<br/>ou handoff de liderança]
  K --> M

```