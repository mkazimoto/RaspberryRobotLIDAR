using System.Device.Gpio;

namespace RaspberryRobot.Robot;

/// <summary>
/// Implementação de PWM por software usando um pino GPIO.
/// Frequência padrão: ~50 Hz (período de 20 ms).
/// Adequado para controle de velocidade de motores DC via L298N.
/// </summary>
internal sealed class SoftwarePwm : IDisposable
{
    private const int PeriodMs = 20; // 50 Hz

    private readonly GpioController _gpio;
    private readonly int            _pin;
    private readonly Thread         _thread;
    private volatile int            _dutyCycle; // 0–100 (%)
    private volatile bool           _running;
    private bool                    _disposed;

    public int DutyCycle
    {
        get => _dutyCycle;
        set => _dutyCycle = Math.Clamp(value, 0, 100);
    }

    public SoftwarePwm(GpioController gpio, int pin)
    {
        _gpio = gpio;
        _pin  = pin;
        _gpio.OpenPin(pin, PinMode.Output);
        _gpio.Write(pin, PinValue.Low);

        _thread = new Thread(PwmLoop)
        {
            Name         = $"SoftPWM-GPIO{pin}",
            IsBackground = true,
            Priority     = ThreadPriority.Highest,
        };
    }

    public void Start()
    {
        _running = true;
        _thread.Start();
    }

    public void Stop()
    {
        _running = false;
        _thread.Join(500);
        if (_gpio.IsPinOpen(_pin))
            _gpio.Write(_pin, PinValue.Low);
    }

    private void PwmLoop()
    {
        while (_running)
        {
            int dc = _dutyCycle;

            if (dc == 0)
            {
                _gpio.Write(_pin, PinValue.Low);
                Thread.Sleep(PeriodMs);
            }
            else if (dc == 100)
            {
                _gpio.Write(_pin, PinValue.High);
                Thread.Sleep(PeriodMs);
            }
            else
            {
                int onMs  = PeriodMs * dc / 100;
                int offMs = PeriodMs - onMs;

                _gpio.Write(_pin, PinValue.High);
                Thread.Sleep(onMs);

                _gpio.Write(_pin, PinValue.Low);
                Thread.Sleep(offMs);
            }
        }
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Stop();
        _gpio.ClosePin(_pin);
    }
}
