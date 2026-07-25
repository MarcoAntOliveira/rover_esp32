```mermaid
graph TD
    subgraph ESP32 ["ESP32 (FreeRTOS)"]
        
        subgraph Core1 ["CORE 1 (Tempo Real / Controle)"]
            T1["<b>TaskControleMotores</b><br/>(Prioridade Alta - ex: 5)"]
            E1["<b>rclc_executor (Fast)</b>"]
            Sub1["Subscriber: /cmd_vel<br/><i>Recebe comandos do PC</i>"]
            Pub1["Publisher: /motor_state<br/><i>Envia estado das rodas (50Hz)</i>"]
            
            T1 --> E1
            E1 --> Sub1
            T1 -->|rcl_publish| Pub1
        end

        subgraph Core0 ["CORE 0 (Comunicação / Diagnóstico)"]
            T2["<b>TaskTelemetria</b><br/>(Prioridade Baixa - ex: 2)"]
            E2["<b>rclc_executor (Slow)</b>"]
            Pub2["Publisher: /battery_state<br/><i>Envia nível de bateria (1Hz)</i>"]
            Pub3["Publisher: /diagnostics<br/><i>Envia erros/logs (0.5Hz)</i>"]
            
            T2 --> E2
            T2 -->|rcl_publish| Pub2
            T2 -->|rcl_publish| Pub3
        end

        Client["<b>micro-ROS Client Transport</b><br/>(Wi-Fi / UDP Socket)"]
        Queue[("<b>FreeRTOS Queue / Mutex</b><br/><i>Troca de dados entre Tasks</i>")]

        Pub1 --> Client
        Pub2 --> Client
        Pub3 --> Client
        Client --> Sub1
    end

    subgraph PC ["Computador (Host Linux)"]
        Agent["<b>micro-ROS Agent</b><br/>(UDP Port 8888)"]
        ROS2["<b>ROS 2 Ecosystem</b><br/>(/cmd_vel, /motor_state, etc.)"]
        Agent <--> ROS2
    end

    %% Comunicação Externa via UDP
    Client <== UDP 8888 ==> Agent

    %% Comunicação Interna FreeRTOS
    T1 <--> Queue
    T2 <--> Queue

    %% Estilos de nós
    style Core1 fill:#1f2937,stroke:#3b82f6,stroke-width:2px,color:#fff
    style Core0 fill:#1f2937,stroke:#10b981,stroke-width:2px,color:#fff
    style PC fill:#111827,stroke:#f59e0b,stroke-width:2px,color:#fff
    style Queue fill:#374151,stroke:#6b7280,stroke-width:1px,color:#fff
    style Client fill:#1e1b4b,stroke:#818cf8,stroke-width:2px,color:#fff
```
