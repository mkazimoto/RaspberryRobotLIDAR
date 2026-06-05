using System.Device.Gpio;

namespace RaspberryRobot.Robot;

/// <summary>
/// Controla dois motores DC via driver L298N (ponte H dupla).
/// 
/// Esquema de pinos padrão (BCM / GPIO numbering):
/// ┌─────────────────┬──────────┬─────────────────────────────────┐
/// │ Raspberry Pi    │ L298N    │ Função                          │
/// ├─────────────────┼──────────┼─────────────────────────────────┤
/// │ GPIO 17         │ IN1      │ Motor Esquerdo – direção A      │
/// │ GPIO 18         │ IN2      │ Motor Esquerdo – direção B      │
/// │ GPIO 27         │ ENA      │ Motor Esquerdo – velocidade PWM │
/// │ GPIO 22         │ IN3      │ Motor Direito  – direção A      │
/// │ GPIO 23         │ IN4      │ Motor Direito  – direção B      │
/// │ GPIO 24         │ ENB      │ Motor Direito  – velocidade PWM │
/// │ GND             │ GND      │ Terra comum                     │
/// └─────────────────┴──────────┴─────────────────────────────────┘
/// </summary>
public sealed class MotorDriver : IDisposable
{
    // ── Pinos padrão ──────────────────────────────────────────────────────
    public const int DefaultLeftIn1  = 17;
    public const int DefaultLeftIn2  = 18;
    public const int DefaultLeftEna  = 27;
    public const int DefaultRightIn1 = 22;
    public const int DefaultRightIn2 = 23;
    public const int DefaultRightEnb = 24;

    // ── Estado ────────────────────────────────────────────────────────────
    private readonly GpioController _gpio;
    private readonly SoftwarePwm    _leftPwm;
    private readonly SoftwarePwm    _rightPwm;
    private readonly int _lIn1, _lIn2;
    private readonly int _rIn1, _rIn2;
    private bool _disposed;

    // ── Construtor ────────────────────────────────────────────────────────
    public MotorDriver(
        int leftIn1  = DefaultLeftIn1,
        int leftIn2  = DefaultLeftIn2,
        int leftEna  = DefaultLeftEna,
        int rightIn1 = DefaultRightIn1,
        int rightIn2 = DefaultRightIn2,
        int rightEnb = DefaultRightEnb)
    {
        _lIn1 = leftIn1;
        _lIn2 = leftIn2;
        _rIn1 = rightIn1;
        _rIn2 = rightIn2;

        _gpio = new GpioController(PinNumberingScheme.Gpio);

        // Abrir pinos de direção
        foreach (int pin in new[] { leftIn1, leftIn2, rightIn1, rightIn2 })
        {
            _gpio.OpenPin(pin, PinMode.Output);
            _gpio.Write(pin, PinValue.Low);
        }

        // Criar e iniciar PWM para os pinos de habilitação
        _leftPwm  = new SoftwarePwm(_gpio, leftEna);
        _rightPwm = new SoftwarePwm(_gpio, rightEnb);
        _leftPwm.Start();
        _rightPwm.Start();

        Brake();
    }

    // ── Comandos de movimento ─────────────────────────────────────────────

    /// <summary>Avança com a velocidade indicada (0–100 %).</summary>
    public void Forward(int speed = 75) =>
        SetMotors(speed, speed, forward: true, forward: true);

    /// <summary>Recua com a velocidade indicada (0–100 %).</summary>
    public void Backward(int speed = 70) =>
        SetMotors(speed, speed, forward: false, forward: false);

    /// <summary>Gira para a esquerda (motor direito avança, esquerdo recua).</summary>
    public void TurnLeft(int speed = 65) =>
        SetMotors(speed, speed, leftForward: false, rightForward: true);

    /// <summary>Gira para a direita (motor esquerdo avança, direito recua).</summary>
    public void TurnRight(int speed = 65) =>
        SetMotors(speed, speed, leftForward: true, rightForward: false);

    /// <summary>Curva suave para a esquerda (ambos avançam, esquerdo mais lento).</summary>
    public void CurveLeft(int outerSpeed = 75, int innerSpeed = 40) =>
        SetMotors(innerSpeed, outerSpeed, leftForward: true, rightForward: true);

    /// <summary>Curva suave para a direita (ambos avançam, direito mais lento).</summary>
    public void CurveRight(int outerSpeed = 75, int innerSpeed = 40) =>
        SetMotors(outerSpeed, innerSpeed, leftForward: true, rightForward: true);

    /// <summary>Para os motores abruptamente (freio).</summary>
    public void Brake()
    {
        _leftPwm.DutyCycle  = 0;
        _rightPwm.DutyCycle = 0;
        _gpio.Write(_lIn1, PinValue.Low);
        _gpio.Write(_lIn2, PinValue.Low);
        _gpio.Write(_rIn1, PinValue.Low);
        _gpio.Write(_rIn2, PinValue.Low);
    }

    /// <summary>
    /// Controle diferencial de velocidade (−100 a +100 para cada motor).
    /// Valores positivos = avançar; negativos = recuar.
    /// </summary>
    public void DifferentialDrive(int leftSpeed, int rightSpeed)
    {
        SetMotors(
            Math.Abs(leftSpeed),  Math.Abs(rightSpeed),
            leftForward:  leftSpeed  >= 0,
            rightForward: rightSpeed >= 0);
    }

    // ── Implementação interna ──────────────────────────────────────────────
    private void SetMotors(int leftSpeed, int rightSpeed, bool leftForward, bool rightForward)
    {
        // Direção motor esquerdo
        _gpio.Write(_lIn1, leftForward  ? PinValue.High : PinValue.Low);
        _gpio.Write(_lIn2, leftForward  ? PinValue.Low  : PinValue.High);

        // Direção motor direito
        _gpio.Write(_rIn1, rightForward ? PinValue.High : PinValue.Low);
        _gpio.Write(_rIn2, rightForward ? PinValue.Low  : PinValue.High);

        // Velocidade via PWM
        _leftPwm.DutyCycle  = Math.Clamp(leftSpeed,  0, 100);
        _rightPwm.DutyCycle = Math.Clamp(rightSpeed, 0, 100);
    }

    // Overload para simplificar chamadas com a mesma direção nos dois lados
    private void SetMotors(int leftSpeed, int rightSpeed, bool forward, bool _) =>
        SetMotors(leftSpeed, rightSpeed, forward, forward);

    // ── IDisposable ────────────────────────────────────────────────────────
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;

        Brake();
        _leftPwm.Dispose();
        _rightPwm.Dispose();

        foreach (int pin in new[] { _lIn1, _lIn2, _rIn1, _rIn2 })
            if (_gpio.IsPinOpen(pin))
                _gpio.ClosePin(pin);

        _gpio.Dispose();
    }
}
