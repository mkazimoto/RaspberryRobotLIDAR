namespace RaspberryRobot.Lidar;

/// <summary>
/// Representa um ponto de medição do LIDAR LDS01RR.
/// </summary>
public sealed class ScanPoint
{
    /// <summary>Ângulo da medição em graus (0–359).</summary>
    public float Angle { get; set; }

    /// <summary>Distância medida em milímetros.</summary>
    public float Distance { get; set; }

    /// <summary>Qualidade do sinal (0–255). Valores abaixo de 10 são ruins.</summary>
    public int Quality { get; set; }

    /// <summary>Indica se a leitura é válida (sem flag de erro e distância > 0).</summary>
    public bool IsValid { get; set; }

    /// <summary>Aviso de intensidade fraca do sinal refletido.</summary>
    public bool StrengthWarning { get; set; }

    public override string ToString() =>
        $"Ang={Angle:F0}° Dist={Distance:F0}mm Q={Quality} Válido={IsValid}";
}
