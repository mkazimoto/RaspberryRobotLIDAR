namespace RaspberryRobot.Navigation;

/// <summary>Comando de movimento gerado pelo sistema de navegação.</summary>
public enum NavigationCommand
{
    /// <summary>Avançar em linha reta.</summary>
    Forward,

    /// <summary>Recuar.</summary>
    Backward,

    /// <summary>Girar completamente para a esquerda (no lugar).</summary>
    TurnLeft,

    /// <summary>Girar completamente para a direita (no lugar).</summary>
    TurnRight,

    /// <summary>Curva suave para a esquerda.</summary>
    CurveLeft,

    /// <summary>Curva suave para a direita.</summary>
    CurveRight,

    /// <summary>Parar os motores.</summary>
    Stop,
}
