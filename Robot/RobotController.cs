using RaspberryRobot.Lidar;
using RaspberryRobot.Navigation;

namespace RaspberryRobot.Robot;

/// <summary>
/// Controlador principal do robô: integra LIDAR, motores e navegação.
/// </summary>
public sealed class RobotController : IDisposable
{
    private readonly LDS01RR           _lidar;
    private readonly MotorDriver       _motors;
    private readonly ObstacleAvoidance _nav;

    private volatile bool         _running;
    private NavigationCommand     _lastCmd  = NavigationCommand.Stop;
    private ScanPoint[]?          _lastScan;
    private bool                  _disposed;

    // Duração mínima de um comando de retrocesso antes de girar (ms)
    private const int BackwardDurationMs = 500;
    private DateTime  _backwardUntil     = DateTime.MinValue;

    public event EventHandler<NavigationCommand>? CommandChanged;

    // ── Construtor ────────────────────────────────────────────────────────
    public RobotController(string lidarPort,
        int leftIn1  = MotorDriver.DefaultLeftIn1,
        int leftIn2  = MotorDriver.DefaultLeftIn2,
        int leftEna  = MotorDriver.DefaultLeftEna,
        int rightIn1 = MotorDriver.DefaultRightIn1,
        int rightIn2 = MotorDriver.DefaultRightIn2,
        int rightEnb = MotorDriver.DefaultRightEnb)
    {
        _lidar  = new LDS01RR(lidarPort);
        _motors = new MotorDriver(leftIn1, leftIn2, leftEna, rightIn1, rightIn2, rightEnb);
        _nav    = new ObstacleAvoidance();

        _lidar.ScanCompleted += OnScanCompleted;
    }

    // ── Propriedades ──────────────────────────────────────────────────────

    /// <summary>Último comando de navegação executado.</summary>
    public NavigationCommand LastCommand => _lastCmd;

    /// <summary>Última varredura completa do LIDAR.</summary>
    public ScanPoint[]? LastScan => _lastScan;

    /// <summary>Velocidade de rotação atual do LIDAR em RPM.</summary>
    public float LidarRpm => _lidar.RotationSpeedRpm;

    /// <summary>Parâmetros de distância do sistema de desvio de obstáculos.</summary>
    public ObstacleAvoidance Navigation => _nav;

    // ── Ciclo de vida ─────────────────────────────────────────────────────
    public void Start()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        _running = true;
        _lidar.Start();
        Console.WriteLine("[Robô] Iniciado. Aguardando LIDAR...");
    }

    public void Stop()
    {
        _running = false;
        _motors.Brake();
        _lidar.Stop();
        Console.WriteLine("[Robô] Parado.");
    }

    // ── Callback de varredura ─────────────────────────────────────────────
    private void OnScanCompleted(object? sender, ScanPoint[] scan)
    {
        if (!_running) return;

        _lastScan = scan;

        // Durante recuo forçado, ignorar novas varreduras até o tempo expirar
        if (DateTime.UtcNow < _backwardUntil) return;

        NavigationCommand cmd = _nav.Evaluate(scan);

        // Se o comando for retrocesso, marcar duração mínima para evitar oscilação
        if (cmd == NavigationCommand.Backward)
            _backwardUntil = DateTime.UtcNow.AddMilliseconds(BackwardDurationMs);

        ExecuteCommand(cmd);
    }

    // ── Execução de comandos ──────────────────────────────────────────────
    private void ExecuteCommand(NavigationCommand cmd)
    {
        if (cmd == _lastCmd) return; // evitar writes GPIO desnecessários

        _lastCmd = cmd;
        CommandChanged?.Invoke(this, cmd);

        switch (cmd)
        {
            case NavigationCommand.Forward:
                _motors.Forward(75);
                break;

            case NavigationCommand.Backward:
                _motors.Backward(60);
                break;

            case NavigationCommand.TurnLeft:
                _motors.TurnLeft(65);
                break;

            case NavigationCommand.TurnRight:
                _motors.TurnRight(65);
                break;

            case NavigationCommand.CurveLeft:
                _motors.CurveLeft(outerSpeed: 75, innerSpeed: 40);
                break;

            case NavigationCommand.CurveRight:
                _motors.CurveRight(outerSpeed: 75, innerSpeed: 40);
                break;

            case NavigationCommand.Stop:
                _motors.Brake();
                break;
        }
    }

    // ── IDisposable ────────────────────────────────────────────────────────
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Stop();
        _lidar.Dispose();
        _motors.Dispose();
    }
}
