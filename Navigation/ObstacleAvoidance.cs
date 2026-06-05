using RaspberryRobot.Lidar;

namespace RaspberryRobot.Navigation;

/// <summary>
/// Sistema de desvio de obstáculos baseado nos dados do LIDAR LDS01RR.
///
/// Setores de análise (ângulo 0° = frente do robô):
///   Frente      : 330°–360° e 0°–30°   (±30° do eixo frontal)
///   Frente-Esq  : 31°–90°
///   Frente-Dir  : 270°–329°
///   Lateral-Esq : 91°–150°
///   Lateral-Dir : 210°–269°
///   Traseira    : 151°–209°
/// </summary>
public sealed class ObstacleAvoidance
{
    // ── Limites de distância ──────────────────────────────────────────────
    /// <summary>Distância crítica: obstáculo imediato — parar e girar.</summary>
    public float CriticalDistanceMm { get; set; } = 300f;   // 30 cm

    /// <summary>Distância de precaução: iniciar desvio gradual.</summary>
    public float CautionDistanceMm  { get; set; } = 600f;   // 60 cm

    /// <summary>Distância mínima válida (ruído e reflexos falsos abaixo disto).</summary>
    public float MinValidDistanceMm { get; set; } = 80f;    //  8 cm

    // ── Estado ────────────────────────────────────────────────────────────
    private NavigationCommand _lastCommand = NavigationCommand.Forward;

    // ── API pública ───────────────────────────────────────────────────────

    /// <summary>
    /// Avalia uma varredura completa de 360° e decide o próximo comando de movimento.
    /// </summary>
    public NavigationCommand Evaluate(ScanPoint[] scan)
    {
        if (scan is null || scan.Length < 360)
            return NavigationCommand.Stop;

        float front     = GetMinDistance(scan, 330, 30);
        float frontLeft = GetMinDistance(scan,  31, 90);
        float frontRight= GetMinDistance(scan, 270, 329);
        float rear      = GetMinDistance(scan, 151, 209);

        NavigationCommand cmd;

        // ── Lógica de decisão hierárquica ─────────────────────────────────
        if (front < CriticalDistanceMm)
        {
            // Obstáculo crítico à frente → recuar brevemente depois girar
            cmd = rear > CriticalDistanceMm
                ? NavigationCommand.Backward
                : ChooseTurn(frontLeft, frontRight);
        }
        else if (front < CautionDistanceMm)
        {
            // Obstáculo próximo → desviar suavemente
            if (frontLeft > frontRight && frontLeft > CautionDistanceMm)
                cmd = NavigationCommand.CurveLeft;
            else if (frontRight > frontLeft && frontRight > CautionDistanceMm)
                cmd = NavigationCommand.CurveRight;
            else
                cmd = ChooseTurn(frontLeft, frontRight);
        }
        else
        {
            // Caminho livre → avançar
            cmd = NavigationCommand.Forward;
        }

        _lastCommand = cmd;
        return cmd;
    }

    // ── Helpers ───────────────────────────────────────────────────────────

    private NavigationCommand ChooseTurn(float leftSpace, float rightSpace) =>
        leftSpace >= rightSpace
            ? NavigationCommand.TurnLeft
            : NavigationCommand.TurnRight;

    /// <summary>
    /// Retorna a menor distância válida dentro do setor angular [start, end].
    /// Suporta setores que cruzam 0°/360° (ex.: 330°–30°).
    /// </summary>
    private float GetMinDistance(ScanPoint[] scan, int startAngle, int endAngle)
    {
        float min = float.MaxValue;

        if (startAngle <= endAngle)
        {
            for (int a = startAngle; a <= endAngle; a++)
                CheckPoint(scan[a], ref min);
        }
        else // setor cruza o eixo 0°
        {
            for (int a = startAngle; a < 360; a++)
                CheckPoint(scan[a], ref min);
            for (int a = 0; a <= endAngle; a++)
                CheckPoint(scan[a], ref min);
        }

        return min == float.MaxValue ? float.MaxValue : min;
    }

    private void CheckPoint(ScanPoint pt, ref float min)
    {
        if (pt.IsValid && pt.Distance >= MinValidDistanceMm)
            min = Math.Min(min, pt.Distance);
    }

    /// <summary>Gera um mapa ASCII 21×21 centrado no robô para exibição no console.</summary>
    public static string BuildAsciiMap(ScanPoint[] scan, int radius = 10)
    {
        int size = radius * 2 + 1;
        char[,] grid = new char[size, size];

        for (int y = 0; y < size; y++)
            for (int x = 0; x < size; x++)
                grid[y, x] = ' ';

        // Escala: cada célula = (2000 mm / radius) por padrão
        float scale = 2000f / radius;

        foreach (var pt in scan)
        {
            if (!pt.IsValid) continue;

            double rad = pt.Angle * Math.PI / 180.0;
            float  dx  = (float)( Math.Sin(rad) * pt.Distance / scale);
            float  dy  = (float)(-Math.Cos(rad) * pt.Distance / scale);

            int gx = radius + (int)Math.Round(dx);
            int gy = radius + (int)Math.Round(dy);

            if (gx >= 0 && gx < size && gy >= 0 && gy < size)
                grid[gy, gx] = '█';
        }

        // Robô no centro
        grid[radius, radius] = '◉';

        var sb = new System.Text.StringBuilder();
        sb.AppendLine("┌" + new string('─', size) + "┐");
        for (int y = 0; y < size; y++)
        {
            sb.Append('│');
            for (int x = 0; x < size; x++)
                sb.Append(grid[y, x]);
            sb.AppendLine("│");
        }
        sb.Append("└" + new string('─', size) + "┘");
        return sb.ToString();
    }
}
