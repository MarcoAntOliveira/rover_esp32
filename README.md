# Rover_Esp32

### Escalonamento das tasks

vai ser usado uma combinação de microros e freertos para transporte e escalonamento das tasks

## Controle

O controle terá uma task dedicada , e ao inves de usar encoders vai o mpu para fechar a malha. o controle será em baixo nivel fazendo o uso maximo de contorle digital.


# Cinemática de Robôs Móveis com Tração Diferencial

Documentação teórica para implementação das equações de movimento no controle de baixo nível do robô com ESP32.

---

## 1. Parâmetros do Sistema

### Geometria do Robô

* $r$: Raio das rodas de tração ($\text{m}$)
* $L$: Distância entre os centros das rodas / bitola ($\text{m}$)

Variáveis das Rodas

* $\omega_e, \omega_d$: Velocidade angular das rodas esquerda e direita ($\text{rad/s}$)
* $v_e, v_d$: Velocidade linear da superfície de cada roda ($\text{m/s}$)

---

## 2. Cinemática Direta

A partir das velocidades de cada roda, calcula-se a velocidade linear ($v$) e a velocidade angular ($\omega$) no centro do robô.

### Velocidades Lineares de Cada Roda

$$
v_e = \omega_e \cdot r
$$

$$
v_d = \omega_d \cdot r
$$

### Velocidade Linear do Robô ($v$)

A velocidade de avanço do centro do robô é a média das velocidades lineares das rodas:

$$
v = \frac{v_d + v_e}{2} = \frac{r (\omega_d + \omega_e)}{2}
$$

### Velocidade Angular do Robô ($\omega$)

A taxa de variação da orientação (guinada / *yaw rate*) depende do diferencial de velocidade:

$$
\omega = \frac{v_d - v_e}{L} = \frac{r (\omega_d - \omega_e)}{L}
$$

---

## 3. Cinemática Inversa

Para comandar o robô a partir de uma velocidade linear $v$ e angular $\omega$ desejadas, calcula-se a velocidade necessária em cada roda:

$$
v_e = v - \frac{\omega \cdot L}{2}
$$

$$
v_d = v + \frac{\omega \cdot L}{2}
$$

---

## 4. Modelo de Navegação 2D (Odometria / Pose)

O estado do robô no plano cartesiano é representado pelo vetor de pose:

$$
\mathbf{q} = \begin{bmatrix} x \\ y \\ \theta \end{bmatrix}
$$

Onde:

* $x, y$: Posição no espaço ($\text{m}$)
* $\theta$: Orientação em relação ao eixo X ($\text{rad}$)

### Equações Diferenciais Contínuas

$$
\dot{x} = \frac{dx}{dt} = v \cdot \cos(\theta)
$$

$$
\dot{y} = \frac{dy}{dt} = v \cdot \sen(\theta)
$$

$$
\dot{\theta} = \frac{d\theta}{dt} = \omega
$$

### Integração Discreta (Método de Euler)

No controle embarcado a cada intervalo $\Delta t$:

$$
x_{k+1} = x_k + v_k \cdot \cos(\theta_k) \cdot \Delta t
$$

$$
y_{k+1} = y_k + v_k \cdot \sen(\theta_k) \cdot \Delta t
$$

$$
\theta_{k+1} = \theta_k + \omega_k \cdot \Delta t
$$

---

## 5. Mapeamento com MPU6050 (Sem Encoders)

Quando não há encoders físicos instalados nas rodas:

* [ ] 
* [ ] 
* $\omega$: Lida diretamente pelo giroscópio no eixo Z do **MPU6050** ($\text{rad/s}$).
* $\theta$: Obtido pela integração de $\omega$ no MPU6050.
* $v$: Estimada via modelo empírico de calibração relacionando o sinal PWM aplicado aos motores com a velocidade medida.
