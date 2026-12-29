```mermaid
flowchart TD
  A[Inicia conexão Wi-Fi] --> B{Wi-Fi conectado?}
  B -->|Não| F[Retry / Timeout]
  F -->|Tentativas ok| A
  F -->|Excedeu limite| FS[FAILSAFE / ABORT]

  B -->|Sim| C{Agente micro-ROS ativo?}
  C -->|Não| G[Aguarda / Reconecta agente]
  G -->|Tentativas ok| C
  G -->|Excedeu limite| FS

  C -->|Sim| P{Pré-voo OK?<br/>IMU, bateria, heartbeat}
  P -->|Não| FS
  P -->|Sim| D[Arma drone]

  D --> E[Decola / Sobe até altitude alvo]
  E --> H{Atingiu altitude?}
  H -->|Sim| M[Operação / Segue MPC do mestre]
  H -->|Não / Timeout| FS

  M --> I{Heartbeat mestre OK?}
  I -->|Sim| M
  I -->|Perda| J[Contingência: base de solo / Hold / RTL]

```