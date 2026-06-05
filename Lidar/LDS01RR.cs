using System.IO.Ports;

namespace RaspberryRobot.Lidar;

/// <summary>
/// Driver para o sensor LIDAR Xiaomi LDS01RR (também conhecido como LDS-01).
/// 
/// Protocolo serial: 115200 baud, 8N1.
/// Cada pacote tem 22 bytes:
///   [0] = 0xFA  (byte de início)
///   [1] = 0xA0..0xF9  (índice do pacote, 90 pacotes × 4 amostras = 360°)
///   [2..3] = velocidade de rotação (LE, unidade = 1/64 RPM)
///   [4..7]  = amostra 0: distLow, distHigh+flags, qualidade, reservado
///   [8..11] = amostra 1
///   [12..15]= amostra 2
///   [16..19]= amostra 3
///   [20..21]= checksum (algoritmo Neato LDS)
/// </summary>
public sealed class LDS01RR : IDisposable
{
    // ── Constantes do protocolo ────────────────────────────────────────────
    private const int PacketSize       = 22;
    private const byte StartByte       = 0xFA;
    private const byte IndexMin        = 0xA0;
    private const byte IndexMax        = 0xF9;
    private const int  BaudRate        = 115200;
    private const int  SamplesPerPkt   = 4;
    private const int  TotalAngles     = 360;

    // ── Estado interno ─────────────────────────────────────────────────────
    private readonly SerialPort  _port;
    private readonly Thread      _thread;
    private readonly ScanPoint[] _buffer = new ScanPoint[TotalAngles];
    private volatile bool        _running;
    private volatile bool        _disposed;
    private bool                 _hasFirstPacket;

    /// <summary>Disparado ao completar uma varredura de 360°.</summary>
    public event EventHandler<ScanPoint[]>? ScanCompleted;

    /// <summary>Velocidade atual de rotação do LIDAR em RPM.</summary>
    public float RotationSpeedRpm { get; private set; }

    // ── Construtor ─────────────────────────────────────────────────────────
    public LDS01RR(string portName)
    {
        for (int i = 0; i < TotalAngles; i++)
            _buffer[i] = new ScanPoint { Angle = i };

        _port = new SerialPort(portName, BaudRate, Parity.None, 8, StopBits.One)
        {
            ReadTimeout  = 2000,
            WriteTimeout = 1000,
        };

        _thread = new Thread(ReadLoop)
        {
            Name         = "LDS01RR-Reader",
            IsBackground = true,
            Priority     = ThreadPriority.AboveNormal,
        };
    }

    // ── API pública ────────────────────────────────────────────────────────
    public void Start()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (_running) return;

        _port.Open();
        _port.DiscardInBuffer();
        _running = true;
        _thread.Start();
    }

    public void Stop()
    {
        _running = false;
        _thread.Join(3000);
        if (_port.IsOpen) _port.Close();
    }

    // ── Loop de leitura ────────────────────────────────────────────────────
    private void ReadLoop()
    {
        Span<byte> packet = stackalloc byte[PacketSize];

        while (_running)
        {
            try
            {
                // 1. Sincronizar no byte de início
                int b = _port.ReadByte();
                if (b != StartByte) continue;

                // 2. Verificar byte de índice válido
                int idx = _port.ReadByte();
                if (idx < IndexMin || idx > IndexMax) continue;

                // 3. Ler os 20 bytes restantes
                packet[0] = StartByte;
                packet[1] = (byte)idx;

                int read = 0;
                while (read < PacketSize - 2)
                {
                    byte[] tmp = new byte[PacketSize - 2 - read];
                    int n = _port.Read(tmp, 0, tmp.Length);
                    for (int i = 0; i < n; i++)
                        packet[2 + read + i] = tmp[i];
                    read += n;
                }

                // 4. Validar checksum
                if (!VerifyChecksum(packet)) continue;

                // 5. Analisar e armazenar amostras
                int packetIndex = idx - IndexMin; // 0–89
                ParsePacket(packet, packetIndex);

                // 6. Ao iniciar um novo ciclo (índice 0), emitir varredura completa
                if (packetIndex == 0 && _hasFirstPacket)
                {
                    var completed = (ScanPoint[])_buffer.Clone();
                    ScanCompleted?.Invoke(this, completed);
                }

                _hasFirstPacket = true;
            }
            catch (TimeoutException)
            {
                // Nenhum dado no timeout — tentar novamente
            }
            catch (Exception) when (!_running)
            {
                break;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine($"[LDS01RR] Erro de leitura: {ex.Message}");
            }
        }
    }

    // ── Processamento de pacotes ───────────────────────────────────────────
    private void ParsePacket(Span<byte> pkt, int packetIndex)
    {
        // Velocidade de rotação (bytes 2-3, little-endian, 1/64 RPM por unidade)
        ushort speedRaw = (ushort)(pkt[2] | (pkt[3] << 8));
        RotationSpeedRpm = speedRaw / 64.0f;

        int baseAngle = packetIndex * SamplesPerPkt;

        for (int i = 0; i < SamplesPerPkt; i++)
        {
            int off = 4 + i * 4;

            byte distLow  = pkt[off];
            byte distHigh = pkt[off + 1];
            byte quality  = pkt[off + 2];
            // pkt[off + 3] é reservado

            bool invalid  = (distHigh & 0x80) != 0;  // bit 7: dado inválido
            bool weakSig  = (distHigh & 0x40) != 0;  // bit 6: sinal fraco

            // Distância: 14 bits (bits 5-0 de distHigh + 8 bits de distLow)
            ushort distMm = (ushort)(distLow | ((distHigh & 0x3F) << 8));

            int angle = (baseAngle + i) % TotalAngles;
            ref ScanPoint pt = ref _buffer[angle];
            pt.Distance        = distMm;
            pt.Quality         = quality;
            pt.IsValid         = !invalid && distMm > 0 && quality > 5;
            pt.StrengthWarning = weakSig;
        }
    }

    // ── Algoritmo de checksum Neato LDS ───────────────────────────────────
    private static bool VerifyChecksum(Span<byte> pkt)
    {
        // Somar 10 palavras de 16 bits (bytes 0–19), deslocar e dobrar
        long chk32 = 0;
        for (int i = 0; i < 10; i++)
        {
            ushort word = (ushort)(pkt[2 * i] | (pkt[2 * i + 1] << 8));
            chk32 = (chk32 << 1) + word;
        }

        long checksum = (chk32 & 0x7FFF) + (chk32 >> 15);
        checksum &= 0x7FFF;

        ushort expected = (ushort)(pkt[20] | (pkt[21] << 8));
        return checksum == expected;
    }

    // ── IDisposable ────────────────────────────────────────────────────────
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Stop();
        _port.Dispose();
    }
}
