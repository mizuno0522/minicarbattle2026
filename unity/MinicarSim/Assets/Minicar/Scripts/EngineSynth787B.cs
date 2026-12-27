// 787B (4 ローター) のエンジン音の合成。実機 (Jetson) で鳴らしている engine_synth.py の音色 b787_live を C# に写したもの (値は同じ)。
// 燃焼ごとのばらつき・燃焼に合わせて噴く雑音・荒さ・響きを足して、実車の録画の音に近づけてある。Unity には依存しない (単体で組み立てて確かめられる)。
// ★値や式を変えたら tools/engine_synth.py も合わせる。乱数の並びは違うので波形は一致しないが、回転・音量・帯域ごとの強さは一致する。
using System;

namespace Minicar
{
    public class EngineSynth787B
    {
        public const int Block = 512;          // この長さごとに運転の状態を更新する (元と同じ)

        // ---- 音色 b787_live
        const int Pulses = 4, Cycle = 4;
        const double Idle = 2050, Red = 11000, Limiter = 11300, Sharp = 3.192, Rasp = 0.52, PipeHz = 798, PipeFb = 0.155, Drive = 0.1, WindLevel = 0.5,
            Direct = 1.211, CutHi = 2128, CutLo = 122, Tilt = 7168, Wobble = 0.035, HpRed = 147.9, Grit = 2.35, IdleMiss = 0.5, BiasGain = 2.535;
        const double LaunchRpm = 6400, RevUp = 19500, RevDown = 8500, ShiftCut = 0.07, ShiftMin = 0.35, Blip = 0.14, DownMin = 0.25, FracUp = 2.8, FracDown = 0.8;
        const double StClutch = 0.36, StMid = 0.08, StTop = 0.035, StRelax = 0.15, StPlay = 0.03;
        const double Cyc = 0.456, Rot = 0.182, Jit = 0.0484, Burst = 0.109, BurstTau = 0.179, Rough = 0.164, Gust = 0.302, Body = 0.162,
            Out = 0.7, Wander = 1.2, WanderDb = 1.03, Cap = 2.2;
        static readonly double[] kGears = { 0.36, 0.52, 0.67, 0.83, 1.0 }, kBias = { 0.00, 0.18, -0.12, 0.07 };
        static readonly double[] kFormHz = { 664, 1412, 1907 }, kFormGain = { 0.42, 0.71, 0.98 };

        readonly double m_Sr;
        readonly bool m_Stretch;
        readonly double m_Volume;
        // 入力 (書くのは画面側のスレッド)
        volatile float m_PedalIn, m_FracIn; volatile bool m_BrakeIn;
        // エンジンの状態
        double m_Frac, m_FracRef, m_Pedal, m_Rpm = Idle, m_CutT, m_BlipT, m_SinceShift = 9, m_Overrun, m_PopEnv, m_Thr;
        int m_Gear = 1;
        readonly double[] m_Lift; int m_LiftN;
        // 合成の状態
        double m_Phase, m_PhLast, m_Amp = 1, m_Wob, m_PrevF0, m_PrevEng, m_PrevRoad, m_PrevWind;
        bool m_HasPh; int m_Event;
        readonly Biquad m_Hp, m_BodyF, m_SpHp, m_SpLow, m_SpLowHp; readonly Biquad[] m_Bp = new Biquad[3];
        readonly Noise m_JitF, m_RoughF, m_GustF, m_BurstF; readonly Band m_RoadF, m_WindF;
        double m_Lp, m_Lp2, m_HpLp; readonly double m_ATilt;
        readonly double[] m_Pipe; int m_PipeI;
        readonly double[] m_RotW = new double[4];
        double m_W1, m_W2, m_Dirt = 1, m_Lvl = 1, m_LvlLast = 1;
        readonly Flutter m_Flutter; readonly Reverb m_Reverb; readonly LookAhead m_Limit;
        readonly double[] m_Buf = new double[Block];
        ulong m_Rng = 0x9E3779B97F4A7C15UL; double m_Spare; bool m_HasSpare;

        public double Rpm => m_Rpm;
        public int Gear => m_Gear;
        public double Frac => m_Frac;

        /// stretch: ミニカー用。1〜2 秒で最高速に届くので、音の上がり方だけゆっくりにする。実車スケールの車では使わない
        /// reverb: 響きのデータ (Resources/EngineReverb787B.bytes、44.1 kHz)。乱数で作り直すと、響きの山谷の位置が変わって低音の大きさが最大 8 dB ずれるので、元と同じものを使う
        public EngineSynth787B(int sampleRate, bool stretch, byte[] reverb, double volume = 1.0)
        {
            m_Sr = sampleRate; m_Stretch = stretch; m_Volume = volume;
            m_PrevF0 = m_Rpm / 60 * Pulses;
            double c = Math.Exp(-2 * Math.PI * 30 / m_Sr);
            m_Hp = new Biquad(c, -c, 0, -c, 0);
            for (int k = 0; k < 3; k++) m_Bp[k] = Biquad.Peak(kFormHz[k], 2.2, m_Sr);
            m_BodyF = Biquad.Peak(259, 1.0, m_Sr);
            m_Pipe = new double[Math.Max(8, (int)Math.Round(m_Sr / PipeHz))];
            m_ATilt = 1 - Math.Exp(-2 * Math.PI * Tilt / m_Sr);
            m_RoadF = new Band(2, 120, 900, m_Sr); m_WindF = new Band(2, 500, 2500, m_Sr);
            m_JitF = new Noise(new Band(2, 15, 180, m_Sr), m_Sr); m_RoughF = new Noise(new Band(2, 15, 120, m_Sr), m_Sr);
            m_GustF = new Noise(new Band(1, 0.8, 6, m_Sr), m_Sr); m_BurstF = new Noise(new Band(1, 348, 3170, m_Sr), m_Sr);
            m_SpHp = Biquad.HighPass(110, m_Sr); m_SpLow = Biquad.LowPass(220, m_Sr); m_SpLowHp = Biquad.HighPass(180, m_Sr);
            m_Lift = new double[Math.Max(1, (int)(0.15 / (Block / m_Sr)))];
            m_Flutter = new Flutter(m_Sr, this);
            m_Reverb = new Reverb(Impulse(reverb), Block);
            m_Limit = new LookAhead(0.95, (int)(m_Sr * 0.005) * 2 + 1);
        }

        /// pedal: アクセル開度 0〜1、brake: ブレーキ中か、speedFrac: 車速 / 最高速
        public void SetInput(double pedal, bool brake, double speedFrac)
        {
            m_PedalIn = (float)Clamp(pedal, 0, 1); m_BrakeIn = brake; m_FracIn = (float)Clamp(speedFrac, 0, 1.2);
        }

        // ------------------------------------------------------------ 運転の状態
        double WheelRpm(int g) => Red * m_Frac / kGears[g - 1];

        void UpdateFrac(double dt, double pedal, double fin)
        {
            if (!m_Stretch) { m_Frac += Clamp(fin - m_Frac, -dt / FracDown, dt / FracUp); return; }
            // 上がるときはゆっくり伸ばし、実車速が落ちたら同じ割合ですぐ落とす
            double ref0 = m_FracRef;
            m_FracRef = fin < 0.01 ? 0 : Math.Max(0, Math.Min(fin + StPlay, Math.Max(fin - StPlay, ref0)));
            if (m_FracRef < ref0) { m_Frac -= Math.Min(m_Frac * (1 - m_FracRef / ref0), dt / FracDown); return; }
            double target = fin;
            if (pedal > 0.85 && fin > 0.5) target = Math.Max(target, 1.0);       // 全開が続く間は最高音へ上げ続ける
            if (m_Frac > target) m_Frac = Math.Max(target, m_Frac - (fin < 0.01 ? 1 / FracDown : StRelax) * dt);
            else if (pedal > 0.05 && !m_BrakeIn)
            {
                double rate = WheelRpm(1) < LaunchRpm ? StClutch : m_Gear == kGears.Length ? StTop : StMid;
                m_Frac = Math.Min(target, m_Frac + rate * (0.4 + 0.6 * pedal) * dt);
            }
        }

        void Update(double dt)
        {
            double fin = m_FracIn, pIn = m_BrakeIn ? 0 : m_PedalIn;
            m_Pedal += (pIn - m_Pedal) * (1 - Math.Exp(-dt / (pIn > m_Pedal ? 0.03 : 0.05)));
            double pedal = m_Pedal;
            m_SinceShift += dt;
            UpdateFrac(dt, pedal, fin);

            // 戻した瞬間 (0.15 秒で 0.35 以上)
            if (m_LiftN < m_Lift.Length) m_Lift[m_LiftN++] = pedal;
            else { Array.Copy(m_Lift, 1, m_Lift, 0, m_Lift.Length - 1); m_Lift[m_Lift.Length - 1] = pedal; }
            double top = 0; for (int i = 0; i < m_LiftN; i++) top = Math.Max(top, m_Lift[i]);
            if (top - pedal > 0.35 && m_Rpm > 0.45 * Red && m_PopEnv < 0.5) { m_PopEnv = 1; m_Lift[0] = pedal; m_LiftN = 1; }

            // ギア
            int n = kGears.Length;
            if (m_Gear < n && WheelRpm(m_Gear) > Red * (0.62 + 0.35 * pedal) && m_SinceShift > ShiftMin && m_CutT <= 0)
            {
                m_Gear++; m_SinceShift = 0;
                if (pedal > 0.3) { m_CutT = ShiftCut; m_PopEnv = Math.Max(m_PopEnv, 0.35); }
            }
            else if (m_Gear > 1 && WheelRpm(m_Gear) < Red * 0.42 && WheelRpm(m_Gear - 1) < Red * 0.9 && m_SinceShift > DownMin)
            {
                m_Gear--; m_SinceShift = 0;
                if (pedal < 0.4 && m_Frac > 0.08) m_BlipT = Blip;
            }

            // 回転数の目標
            double coupled = Math.Max(Idle, WheelRpm(m_Gear)), target = coupled;
            if (WheelRpm(1) < LaunchRpm)
            {
                double free = Idle + (LaunchRpm - Idle) * pedal;                                       // 半クラッチ
                if (m_Frac < 0.01) free = Idle + (Red - Idle) * Math.Pow(Math.Max(0, pedal), 1.3);       // 停車中の空ぶかし
                target = Math.Max(coupled, free);
            }
            double thr = pedal;
            if (m_CutT > 0) { m_CutT -= dt; thr = 0; target = Math.Min(target, m_Rpm); }
            if (m_BlipT > 0) { m_BlipT -= dt; thr = Math.Max(thr, 0.75); target = Math.Max(target, coupled * 1.05); }
            target = Math.Min(target, Limiter);
            if (target > m_Rpm)
            {
                double r = m_Rpm + RevUp * (0.25 + 0.75 * Math.Max(thr, 0.2)) * dt;
                if (m_Frac > 0.01 && m_CutT <= 0) r = Math.Max(r, m_Rpm + (Math.Min(coupled, target) - m_Rpm) * (1 - Math.Exp(-dt / 0.04)));
                m_Rpm = Math.Min(target, r);
            }
            else
            {
                double rate = RevDown * (target <= coupled * 1.01 && m_Frac > 0.01 ? 1.0 : 0.7);
                m_Rpm = Math.Max(target, m_Rpm - Math.Max(rate * dt, (m_Rpm - target) * (1 - Math.Exp(-dt / 0.06))));
            }
            if (m_Rpm > Limiter * 0.995 && thr > 0.5) { m_Rpm -= 350 * Uni(); thr *= 0.3; }              // レブリミッター
            m_Overrun += ((thr < 0.08 && m_Rpm > 0.35 * Red ? 1 : 0) - m_Overrun) * (1 - Math.Exp(-dt / 0.08));
            m_PopEnv *= Math.Exp(-dt / 0.7);
            m_Thr = thr;
        }

        // ------------------------------------------------------------ 音
        /// 次の 512 サンプル (モノラル、-0.95〜0.95) を out_ に書く
        public void Render(float[] out_)
        {
            const int n = Block; double sr = m_Sr, dt = n / sr;
            Update(dt);
            double rpm = m_Rpm, thr = m_Thr, load = rpm / Red, frac = Math.Min(1, m_Frac);
            double f0 = rpm / 60 * Pulses, f00 = m_PrevF0; m_PrevF0 = f0;
            // 荒れ具合と音量をゆっくり動かす
            double a7 = Math.Exp(-dt / 0.7);
            m_W1 = a7 * m_W1 + Math.Sqrt(1 - a7 * a7) * Gauss(); m_W2 = a7 * m_W2 + (1 - a7) * m_W1 * 1.41;
            double w = Clamp(m_W2, -2, 2);
            m_Dirt = Math.Exp(Wander * w); m_LvlLast = m_Lvl; m_Lvl = Math.Pow(10, WanderDb * w / 20);

            double jitter = Rasp * (1 - 0.65 * load), low = Clamp(1 - (rpm - Idle) / 2500, 0, 1) * (1 - thr);
            double skip = 0.45 * m_Overrun * (1 - 0.4 * load) + IdleMiss * low * low;
            double tau = 1 / (Math.Max(f0, 1) * Sharp * (0.7 + 0.6 * thr)), grit = Rasp * Grit * (1 - 0.85 * load) * (1 + 1.5 * m_Overrun);
            double drive = 1 + Drive * (0.3 + 0.7 * thr), tDrive = Math.Tanh(drive);
            double cut = (CutLo + (CutHi - CutLo) * Clamp(0.4 * thr + 0.6 * load, 0, 1)) * (1 - 0.35 * m_Overrun);
            double aLp = 1 - Math.Exp(-2 * Math.PI * cut / sr), aHp = 1 - Math.Exp(-2 * Math.PI * HpRed * load / sr);
            double burst = Burst * m_Dirt * (0.35 + 0.65 * thr), rough = Math.Min(0.5, Rough * m_Dirt);
            double eng1 = (0.12 + 0.30 * thr) * (0.55 + 0.45 * load) * (1 - 0.25 * m_Overrun), eng0 = m_PrevEng; m_PrevEng = eng1;
            double wob = m_Wob, ph = m_Phase, last = m_HasPh ? m_PhLast : double.NegativeInfinity;
            for (int i = 0; i < n; i++)
            {
                double f = f00 + (f0 - f00) * i / n;
                ph += f * (1 + Wobble * wob) / sr;
                double p = Math.Max(last, ph + Jit * m_JitF.Next(Gauss()));                             // 燃焼の時刻を揺らす (時間は戻さない)
                if (!double.IsNegativeInfinity(last) && Math.Floor(p) > Math.Floor(last)) Fire(jitter, skip);
                last = p;
                double u = p - Math.Floor(p), since = u / Math.Max(f, 1);
                double x = m_Amp * Math.Exp(-since / tau) * (1 + grit * (2 * Uni() - 1));
                double hp = m_Hp.Next(x); m_HpLp += (hp - m_HpLp) * aHp; hp -= m_HpLp;                    // 高回転ほど低域を切る
                double y = Direct * hp;
                for (int k = 0; k < 3; k++) y += kFormGain[k] * m_Bp[k].Next(hp);
                y += PipeFb * m_Pipe[m_PipeI]; m_Pipe[m_PipeI] = y; if (++m_PipeI >= m_Pipe.Length) m_PipeI = 0;
                m_Lp += (Math.Tanh(drive * y) / tDrive - m_Lp) * aLp; m_Lp2 += (m_Lp - m_Lp2) * m_ATilt;
                // 燃焼に合わせて噴く雑音と胴鳴り、荒さ
                double e = m_Lp2 + burst * m_Amp * Math.Exp(-u / BurstTau) * m_BurstF.Next(Gauss()) + Body * m_BodyF.Next(hp);
                e *= Math.Max(0.05, 1 + rough * m_RoughF.Next(Gauss()) + Gust * m_GustF.Next(Gauss()));
                m_Buf[i] = e * (eng0 + (eng1 - eng0) * i / (n - 1));
            }
            double b = Math.Floor(ph); m_Phase = ph - b; m_PhLast = last - b; m_HasPh = true;

            m_Flutter.Run(m_Buf);
            for (int i = 0; i < n; i++) m_Buf[i] *= m_LvlLast + (m_Lvl - m_LvlLast) * i / (n - 1);
            m_Reverb.Run(m_Buf);
            // 走行音 (路面・風) と、小さいスピーカー向けの仕上げ
            double road1 = 0.10 * Math.Min(1, frac * 1.4), wind1 = 0.10 * WindLevel * frac * frac;
            for (int i = 0; i < n; i++)
            {
                double nz = 2 * Uni() - 1, t = (double)i / (n - 1);
                double y = m_Buf[i] + 3 * m_RoadF.Next(nz) * (m_PrevRoad + (road1 - m_PrevRoad) * t) + m_WindF.Next(nz) * (m_PrevWind + (wind1 - m_PrevWind) * t);
                double lo = m_SpLow.Next(y), harm = m_SpLowHp.Next(Math.Abs(lo) * 2);                     // 出ない低音を倍音で補う
                y = (m_SpHp.Next(y) + 0.6 * harm) * Out * m_Volume;
                out_[i] = (float)m_Limit.Next(y);
            }
            m_PrevRoad = road1; m_PrevWind = wind1;
        }

        // 1 発の燃焼: 強さを決める
        void Fire(double jitter, double skip)
        {
            int k = m_Event++ % Cycle;
            double a = 1 + Rasp * BiasGain * kBias[k] + jitter * 0.5 * (2 * Uni() - 1);
            for (int j = 0; j < 4; j++) m_RotW[j] += -0.04 * m_RotW[j] + 0.28 * Gauss();
            double z = Math.Min(0.8, Cyc * m_Dirt) * Gauss() + Math.Log(Math.Max(0.1, 1 + Rot * m_RotW[k])), c = Math.Log(Cap);
            a *= Math.Exp(z > 0 ? c * Math.Tanh(z / c) : z);
            if (skip > 0 && Uni() < skip) a *= 0.12 + 0.25 * Uni();
            m_Amp = a;
            m_Wob += (2 * Uni() - 1 - m_Wob) * 0.15;
        }

        // 先頭 4 バイト = 最大値 (float)、続けて 16 ビット整数。再生の周波数が違えば補間する
        double[] Impulse(byte[] d)
        {
            int m = (d.Length - 4) / 2; double top = BitConverter.ToSingle(d, 0) / 32767, st = 44100 / m_Sr; var a = new double[m];
            for (int i = 0; i < m; i++) a[i] = BitConverter.ToInt16(d, 4 + 2 * i) * top;
            if (Math.Abs(st - 1) < 1e-9) return a;
            var o = new double[(int)(m / st)]; double cut = Math.Min(1, 1 / st);
            for (int i = 0; i < o.Length; i++)
            {
                double p = i * st, y = 0; int c = (int)p;
                for (int k = Math.Max(0, c - 23); k <= Math.Min(m - 1, c + 24); k++)
                {
                    double x = p - k, z = Math.PI * x * cut; y += a[k] * cut * (Math.Abs(z) < 1e-9 ? 1 : Math.Sin(z) / z) * (0.5 + 0.5 * Math.Cos(Math.PI * x / 25));
                }
                o[i] = y * st;
            }
            return o;
        }

        // ------------------------------------------------------------ 部品
        static double Clamp(double v, double a, double b) => v < a ? a : v > b ? b : v;

        double Uni()
        {
            m_Rng ^= m_Rng << 13; m_Rng ^= m_Rng >> 7; m_Rng ^= m_Rng << 17;
            return (m_Rng >> 11) * (1.0 / 9007199254740992.0);
        }

        double Gauss()
        {
            if (m_HasSpare) { m_HasSpare = false; return m_Spare; }
            double u, v, s;
            do { u = 2 * Uni() - 1; v = 2 * Uni() - 1; s = u * u + v * v; } while (s >= 1 || s < 1e-300);
            s = Math.Sqrt(-2 * Math.Log(s) / s); m_Spare = v * s; m_HasSpare = true; return u * s;
        }

        class Biquad
        {
            readonly double b0, b1, b2, a1, a2; double z1, z2;
            public Biquad(double b0, double b1, double b2, double a1, double a2) { this.b0 = b0; this.b1 = b1; this.b2 = b2; this.a1 = a1; this.a2 = a2; }
            public double Next(double x) { double y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
            public static Biquad Peak(double hz, double q, double sr)
            {
                double w = 2 * Math.PI * Math.Min(hz, sr * 0.45) / sr, al = Math.Sin(w) / (2 * q), a0 = 1 + al;
                return new Biquad(al / a0, 0, -al / a0, -2 * Math.Cos(w) / a0, (1 - al) / a0);
            }
            public static Biquad LowPass(double hz, double sr) => Butter(hz, sr, false);
            public static Biquad HighPass(double hz, double sr) => Butter(hz, sr, true);
            static Biquad Butter(double hz, double sr, bool high)
            {
                double w = 2 * Math.PI * hz / sr, c = Math.Cos(w), al = Math.Sin(w) / Math.Sqrt(2), a0 = 1 + al, g = (high ? 1 + c : 1 - c) / a0;
                return new Biquad(g / 2, high ? -g : g, g / 2, -2 * c / a0, (1 - al) / a0);
            }
            /// 周波数 w [rad] での強さの 2 乗
            public double Power(double w)
            {
                double c1 = Math.Cos(w), s1 = Math.Sin(w), c2 = Math.Cos(2 * w), s2 = Math.Sin(2 * w);
                double nr = b0 + b1 * c1 + b2 * c2, ni = b1 * s1 + b2 * s2, dr = 1 + a1 * c1 + a2 * c2, di = a1 * s1 + a2 * s2;
                return (nr * nr + ni * ni) / (dr * dr + di * di);
            }
        }

        /// バターワースの帯域フィルタ (1 次または 2 次。scipy.signal.butter と同じ特性)
        class Band
        {
            readonly Biquad[] m_S; double m_G = 1;
            public Band(int order, double lo, double hi, double sr)
            {
                double k = 2 * sr, w1 = k * Math.Tan(Math.PI * lo / sr), w2 = k * Math.Tan(Math.PI * hi / sr), bw = w2 - w1, w0 = w1 * w2;
                m_S = new Biquad[order];
                if (order == 1) m_S[0] = Section(bw, w0, k);
                else
                {
                    // 低域の極 p = (-1 + i)/√2 を帯域へ移す: s² − p·bw·s + w0 = 0 の 2 根。それぞれ共役と組にして 1 段にする
                    double pr = -bw / Math.Sqrt(2), pi = bw / Math.Sqrt(2), dr = pr * pr - pi * pi - 4 * w0, di = 2 * pr * pi;
                    double mag = Math.Sqrt(Math.Sqrt(dr * dr + di * di)), arg = Math.Atan2(di, dr) / 2, qr = mag * Math.Cos(arg), qi = mag * Math.Sin(arg);
                    for (int j = 0; j < 2; j++)
                    {
                        double sg = j == 0 ? 1 : -1, sr_ = (pr + sg * qr) / 2, si = (pi + sg * qi) / 2;
                        m_S[j] = Section(-2 * sr_, sr_ * sr_ + si * si, k);
                    }
                }
                m_G = 1 / Math.Sqrt(Power(2 * Math.Atan(Math.Sqrt(w0) / k)));                 // 帯域の中心で 1 倍
            }
            // s / (s² + a·s + b) を双一次変換
            static Biquad Section(double a, double b, double k)
            {
                double d = k * k + a * k + b;
                return new Biquad(k / d, 0, -k / d, 2 * (b - k * k) / d, (k * k - a * k + b) / d);
            }
            public double Next(double x) { x *= m_G; for (int i = 0; i < m_S.Length; i++) x = m_S[i].Next(x); return x; }
            public double Power(double w) { double p = m_G * m_G; for (int i = 0; i < m_S.Length; i++) p *= m_S[i].Power(w); return p; }
        }

        /// 標準偏差 1 の白色雑音を入れると、標準偏差 1 で出てくる帯域フィルタ
        class Noise
        {
            readonly Band m_B; readonly double m_G;
            public Noise(Band b, double sr)
            {
                m_B = b; double s = 0, f0 = 0.02, p0 = b.Power(2 * Math.PI * f0 / sr);
                const int N = 3000; double r = Math.Pow(sr / 2 * 0.9999 / f0, 1.0 / N);
                for (int i = 0; i < N; i++) { double f1 = f0 * r, p1 = b.Power(2 * Math.PI * f1 / sr); s += (p0 + p1) / 2 * (f1 - f0); f0 = f1; p0 = p1; }
                m_G = 1 / Math.Sqrt(s / (sr / 2));
            }
            public double Next(double x) => m_B.Next(x * m_G);
        }

        /// 長さがゆっくり動く反射を 3 本重ねる
        class Flutter
        {
            static readonly double[] kMs = { 2.56, 10.1, 23.2 };
            const double Gain = 0.49, DepthMs = 2.1, RateHz = 0.83;
            readonly double[] m_W = new double[3], m_W2 = new double[3], m_D = new double[3], m_Buf; readonly double m_Sr; readonly int m_M; readonly EngineSynth787B m_O;
            public Flutter(double sr, EngineSynth787B o)
            {
                m_Sr = sr; m_O = o; for (int k = 0; k < 3; k++) m_D[k] = kMs[k] * sr / 1000;
                m_M = (int)(m_D[2] + 5 * DepthMs * sr / 1000) + 4; m_Buf = new double[m_M + Block];
            }
            public void Run(double[] x)
            {
                int n = Block; double a = Math.Exp(-2 * Math.PI * RateHz * n / m_Sr), depth = DepthMs * m_Sr / 1000, norm = 1 / Math.Sqrt(1 + 3 * Gain * Gain);
                double sc = Math.Sqrt((1 + a) / (1 - a) * (1 - a * a) / (1 + a * a));
                Array.Copy(x, 0, m_Buf, m_M, n);
                for (int k = 0; k < 3; k++)
                {
                    m_W[k] = a * m_W[k] + Math.Sqrt(1 - a * a) * m_O.Gauss(); m_W2[k] = a * m_W2[k] + (1 - a) * m_W[k];
                    double d0 = m_D[k], d1 = Clamp(kMs[k] * m_Sr / 1000 + depth * m_W2[k] * sc, 1, m_M - 2.0), g = k == 1 ? -Gain : Gain; m_D[k] = d1;
                    for (int i = 0; i < n; i++)
                    {
                        double p = i + m_M - (d0 + (d1 - d0) * i / n); int j = (int)p; double fr = p - j;
                        x[i] += g * (m_Buf[j] * (1 - fr) + m_Buf[Math.Min(j + 1, n + m_M - 1)] * fr);
                    }
                }
                for (int i = 0; i < n; i++) x[i] *= norm;
                Array.Copy(m_Buf, n, m_Buf, 0, m_M);
            }
        }

        /// 先読みの音量制限。山の手前からなめらかに下げるので波形の頭をつぶさない (約 10 ms 遅れる)
        class LookAhead
        {
            readonly double m_Top; readonly int m_W; readonly double[] m_X, m_Min, m_Q; readonly long[] m_Qi; int m_H, m_T; long m_N; double m_Sum;
            public LookAhead(double top, int w)
            {
                m_Top = top; m_W = w; m_X = new double[w]; m_Min = new double[w]; m_Q = new double[w + 1]; m_Qi = new long[w + 1];
                for (int i = 0; i < w; i++) m_Min[i] = 1;
                m_Sum = w;
            }
            public double Next(double x)
            {
                double r = Math.Min(1, m_Top / Math.Max(Math.Abs(x), 1e-9)); int L = m_W + 1;
                while (m_H != m_T && m_Q[(m_T + L - 1) % L] >= r) m_T = (m_T + L - 1) % L;       // 直近 w 個の最小 (単調な列)
                m_Q[m_T] = r; m_Qi[m_T] = m_N; m_T = (m_T + 1) % L;
                if (m_Qi[m_H] <= m_N - m_W) m_H = (m_H + 1) % L;
                int i = (int)(m_N % m_W);
                m_Sum += m_Q[m_H] - m_Min[i]; m_Min[i] = m_Q[m_H];
                m_X[i] = x; m_N++;
                if (i == m_W - 1) { m_Sum = 0; for (int k = 0; k < m_W; k++) m_Sum += m_Min[k]; }   // 足し引きの誤差をためない
                return m_X[(int)(m_N % m_W)] * m_Sum / m_W;
            }
        }

        /// 響き。長い残響をブロックごとに区切って畳み込む
        class Reverb
        {
            readonly int m_B, m_F, m_P; readonly double[][] m_Hr, m_Hi, m_Xr, m_Xi; readonly double[] m_Ar, m_Ai, m_Last, m_Cos, m_Sin; readonly int[] m_Bit; int m_Pos;
            public Reverb(double[] ir, int block)
            {
                m_B = block; m_F = 2 * block; m_P = (ir.Length + block - 1) / block;
                m_Cos = new double[block]; m_Sin = new double[block]; for (int i = 0; i < block; i++) { m_Cos[i] = Math.Cos(2 * Math.PI * i / m_F); m_Sin[i] = -Math.Sin(2 * Math.PI * i / m_F); }
                m_Bit = new int[m_F]; for (int i = 1, j = 0; i < m_F; i++) { int b = m_F >> 1; for (; (j & b) != 0; b >>= 1) j ^= b; j ^= b; m_Bit[i] = j; }
                m_Ar = new double[m_F]; m_Ai = new double[m_F]; m_Last = new double[block];
                m_Hr = new double[m_P][]; m_Hi = new double[m_P][]; m_Xr = new double[m_P][]; m_Xi = new double[m_P][];
                for (int p = 0; p < m_P; p++)
                {
                    m_Hr[p] = new double[m_F]; m_Hi[p] = new double[m_F]; m_Xr[p] = new double[m_F]; m_Xi[p] = new double[m_F];
                    for (int i = 0; i < block && p * block + i < ir.Length; i++) m_Hr[p][i] = ir[p * block + i];
                    Fft(m_Hr[p], m_Hi[p]);
                }
            }
            public void Run(double[] x)
            {
                m_Pos = (m_Pos + m_P - 1) % m_P; var xr = m_Xr[m_Pos]; var xi = m_Xi[m_Pos];
                for (int i = 0; i < m_B; i++) { xr[i] = m_Last[i]; xr[m_B + i] = x[i]; m_Last[i] = x[i]; }
                Array.Clear(xi, 0, m_F); Fft(xr, xi);
                Array.Clear(m_Ar, 0, m_F); Array.Clear(m_Ai, 0, m_F);
                for (int p = 0; p < m_P; p++)
                {
                    int q = (m_Pos + p) % m_P; double[] ar = m_Xr[q], ai = m_Xi[q], hr = m_Hr[p], hi = m_Hi[p];
                    for (int i = 0; i <= m_B; i++) { m_Ar[i] += ar[i] * hr[i] - ai[i] * hi[i]; m_Ai[i] += ar[i] * hi[i] + ai[i] * hr[i]; }
                }
                for (int i = 1; i < m_B; i++) { m_Ar[m_F - i] = m_Ar[i]; m_Ai[m_F - i] = -m_Ai[i]; }
                for (int i = 0; i < m_F; i++) m_Ai[i] = -m_Ai[i];                                 // 逆変換 = 共役を取って変換
                Fft(m_Ar, m_Ai);
                for (int i = 0; i < m_B; i++) x[i] += m_Ar[m_B + i] / m_F;
            }
            void Fft(double[] r, double[] im)
            {
                for (int i = 0; i < m_F; i++) { int j = m_Bit[i]; if (i < j) { double t = r[i]; r[i] = r[j]; r[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; } }
                for (int len = 2; len <= m_F; len <<= 1)
                {
                    int h = len >> 1, st = m_F / len;
                    for (int s = 0; s < m_F; s += len)
                        for (int k = 0; k < h; k++)
                        {
                            double c = m_Cos[k * st], d = m_Sin[k * st]; int a = s + k, b = a + h;
                            double tr = r[b] * c - im[b] * d, ti = r[b] * d + im[b] * c;
                            r[b] = r[a] - tr; im[b] = im[a] - ti; r[a] += tr; im[a] += ti;
                        }
                }
            }
        }
    }

    /// スタート前の空ぶかし。止まったまま 1 秒たったら 1〜3 回あおり、1.5〜4 秒休むのを繰り返す
    public class IdleRev
    {
        readonly Random m_R = new Random(3); readonly System.Collections.Generic.Queue<double[]> m_Plan = new System.Collections.Generic.Queue<double[]>(); double m_Still;
        double U(double a, double b) => a + (b - a) * m_R.NextDouble();
        public double Step(double dt)
        {
            m_Still += dt; if (m_Still < 1.0) return 0;
            if (m_Plan.Count == 0)
            {
                for (int i = m_R.Next(1, 4); i > 0; i--) { m_Plan.Enqueue(new[] { U(0.16, 0.32), U(0.5, 0.85) }); m_Plan.Enqueue(new[] { U(0.30, 0.60), 0.0 }); }
                m_Plan.Enqueue(new[] { U(1.5, 4.0), 0.0 });
            }
            var s = m_Plan.Peek(); s[0] -= dt; if (s[0] <= 0) m_Plan.Dequeue();
            return s[1];
        }
    }
}
