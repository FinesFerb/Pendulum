using System.Drawing.Drawing2D;
using Timer = System.Windows.Forms.Timer;

namespace Pendulum
{
    // Вектор в однородных координатах 2D (x, y, w)
    public struct Vector3H
    {
        public float X, Y, W;

        public Vector3H(float x, float y, float w = 1.0f)
        {
            X = x; Y = y; W = w;
        }

        public PointF ToPointF()
        {
            if (Math.Abs(W) < 0.0001f)
                return new PointF(X, Y);
            return new PointF(X / W, Y / W);
        }

        public static Vector3H FromPointF(PointF point)
        {
            return new Vector3H(point.X, point.Y, 1.0f);
        }

        public static Vector3H operator *(Matrix3x3 m, Vector3H v)
        {
            return new Vector3H(
                m.M11 * v.X + m.M12 * v.Y + m.M13 * v.W,
                m.M21 * v.X + m.M22 * v.Y + m.M23 * v.W,
                m.M31 * v.X + m.M32 * v.Y + m.M33 * v.W
            );
        }
    }

    // Матрица 3x3 для 2D преобразований в однородных координатах
    public class Matrix3x3
    {
        // Элементы матрицы:
        // [ M11 M12 M13 ]   [ a b tx ]
        // [ M21 M22 M23 ] = [ c d ty ]
        // [ M31 M32 M33 ]   [ 0 0 1  ]
        public float M11, M12, M13;
        public float M21, M22, M23;
        public float M31, M32, M33;

        public Matrix3x3()
        {
            // Единичная матрица
            M11 = M22 = M33 = 1.0f;
            M12 = M13 = M21 = M23 = M31 = M32 = 0.0f;
        }

        // Создание матрицы вращения
        public static Matrix3x3 CreateRotation(float angleDegrees)
        {
            float angle = angleDegrees * (float)Math.PI / 180f;
            float cos = (float)Math.Cos(angle);
            float sin = (float)Math.Sin(angle);

            return new Matrix3x3
            {
                M11 = cos,
                M12 = -sin,
                M13 = 0,
                M21 = sin,
                M22 = cos,
                M23 = 0,
                M31 = 0,
                M32 = 0,
                M33 = 1
            };
        }

        // Создание матрицы перемещения
        public static Matrix3x3 CreateTranslation(float tx, float ty)
        {
            return new Matrix3x3
            {
                M11 = 1,
                M12 = 0,
                M13 = tx,
                M21 = 0,
                M22 = 1,
                M23 = ty,
                M31 = 0,
                M32 = 0,
                M33 = 1
            };
        }

        // Создание матрицы масштабирования
        public static Matrix3x3 CreateScale(float sx, float sy)
        {
            return new Matrix3x3
            {
                M11 = sx,
                M12 = 0,
                M13 = 0,
                M21 = 0,
                M22 = sy,
                M23 = 0,
                M31 = 0,
                M32 = 0,
                M33 = 1
            };
        }

        // Умножение матриц (композиция преобразований)
        public static Matrix3x3 operator *(Matrix3x3 a, Matrix3x3 b)
        {
            return new Matrix3x3
            {
                M11 = a.M11 * b.M11 + a.M12 * b.M21 + a.M13 * b.M31,
                M12 = a.M11 * b.M12 + a.M12 * b.M22 + a.M13 * b.M32,
                M13 = a.M11 * b.M13 + a.M12 * b.M23 + a.M13 * b.M33,

                M21 = a.M21 * b.M11 + a.M22 * b.M21 + a.M23 * b.M31,
                M22 = a.M21 * b.M12 + a.M22 * b.M22 + a.M23 * b.M32,
                M23 = a.M21 * b.M13 + a.M22 * b.M23 + a.M23 * b.M33,

                M31 = a.M31 * b.M11 + a.M32 * b.M21 + a.M33 * b.M31,
                M32 = a.M31 * b.M12 + a.M32 * b.M22 + a.M33 * b.M32,
                M33 = a.M31 * b.M13 + a.M32 * b.M23 + a.M33 * b.M33
            };
        }

        // Применение матрицы к точке (удобный метод)
        public PointF TransformPoint(PointF point)
        {
            Vector3H v = Vector3H.FromPointF(point);
            Vector3H result = this * v;
            return result.ToPointF();
        }

        // Получение строкового представления матрицы (для отладки)
        public override string ToString()
        {
            return string.Format("[{0:F2}, {1:F2}, {2:F2}]\n[{3:F2}, {4:F2}, {5:F2}]\n[{6:F2}, {7:F2}, {8:F2}]",
                M11, M12, M13, M21, M22, M23, M31, M32, M33);
        }
    }

    public partial class MainForm : Form
    {
        // Физические параметры
        private float pendulumLength = 200f;
        private float pendulumAngle = 60f;
        private float angularVelocity = 0f;
        private float gravity = 9.8f;
        private float damping = 0.995f;

        // Матрицы преобразований
        private Matrix3x3 rotationMatrix;
        private Matrix3x3 translationMatrix;
        private Matrix3x3 scaleMatrix;
        private Matrix3x3 compositeMatrix;

        // Визуальные параметры
        private Color pivotColor = Color.Gold;
        private Color rodColor = Color.SteelBlue;
        private Color ballColor = Color.Crimson;
        private Color trailColor = Color.FromArgb(100, 255, 100, 100);
        private float ballRadius = 20f;
        private float pivotRadius = 10f;

        // Анимация
        private Timer animationTimer;
        private bool isRunning = true;
        private float timeScale = 1.0f;

        // Траектория (храним в однородных координатах)
        private Vector3H[] trail = new Vector3H[100];
        private int trailIndex = 0;
        private bool showTrail = true;

        // Элементы управления
        private Panel controlPanel;
        private TrackBar tbLength, tbAngle, tbGravity, tbSpeed, tbDamping;
        private Button btnStartStop, btnReset, btnClearTrail;
        private CheckBox cbTrail, cbPhysics;
        private Label lblInfo;
        private NumericUpDown nudTimeScale;
        private Label lblMatrixInfo;

        public MainForm()
        {
            InitializeForm();
            InitializeControls();
            InitializeMatrices();
            InitializeTrail();
            StartAnimation();
        }

        private void InitializeForm()
        {
            this.Text = "Маятник на Однородных Координатах";
            this.BackColor = Color.FromArgb(240, 245, 255);
            this.ClientSize = new Size(1000, 700);
            this.DoubleBuffered = true;
            this.Paint += MainForm_Paint;
            this.Resize += MainForm_Resize;
        }

        private void InitializeMatrices()
        {
            // Инициализация всех матриц
            rotationMatrix = Matrix3x3.CreateRotation(pendulumAngle);
            translationMatrix = Matrix3x3.CreateTranslation(ClientSize.Width / 2f, ClientSize.Height / 3f);
            scaleMatrix = Matrix3x3.CreateScale(1.0f, 1.0f);

            // Композитная матрица: T * R * S (сначала масштабирование, затем вращение, затем перенос)
            compositeMatrix = translationMatrix * rotationMatrix * scaleMatrix;
        }

        private void UpdateMatrices()
        {
            // Обновляем матрицу вращения на основе текущего угла
            rotationMatrix = Matrix3x3.CreateRotation(pendulumAngle);

            // Обновляем матрицу переноса (на случай изменения размера окна)
            translationMatrix = Matrix3x3.CreateTranslation(ClientSize.Width / 2f, ClientSize.Height / 3f);

            // Обновляем композитную матрицу
            compositeMatrix = translationMatrix * rotationMatrix * scaleMatrix;
        }

        private void InitializeControls()
        {
            // Панель управления слева
            controlPanel = new Panel
            {
                BackColor = Color.FromArgb(230, 235, 245),
                Size = new Size(250, 680),
                Location = new Point(10, 10),
                Padding = new Padding(10),
                BorderStyle = BorderStyle.FixedSingle
            };

            int yPos = 10;

            // Заголовок
            var lblTitle = new Label
            {
                Text = "Маятник на матрицах 3x3",
                Font = new Font("Arial", 12, FontStyle.Bold),
                ForeColor = Color.DarkBlue,
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblTitle);
            yPos += 35;

            // Длина маятника
            var lblLength = new Label
            {
                Text = $"Длина: {pendulumLength:F0} см",
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblLength);
            yPos += 25;

            tbLength = new TrackBar
            {
                Location = new Point(10, yPos),
                Size = new Size(200, 45),
                Minimum = 50,
                Maximum = 400,
                Value = (int)pendulumLength,
                TickFrequency = 50,
                BackColor = SystemColors.Window
            };
            tbLength.ValueChanged += (s, e) =>
            {
                pendulumLength = tbLength.Value;
                lblLength.Text = $"Длина: {pendulumLength:F0} см";
            };
            controlPanel.Controls.Add(tbLength);
            yPos += 50;

            // Начальный угол
            var lblAngle = new Label
            {
                Text = $"Начальный угол: {pendulumAngle:F0}°",
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblAngle);
            yPos += 25;

            tbAngle = new TrackBar
            {
                Location = new Point(10, yPos),
                Size = new Size(200, 45),
                Minimum = 1,
                Maximum = 179,
                Value = (int)pendulumAngle,
                TickFrequency = 30,
                BackColor = SystemColors.Window
            };
            tbAngle.ValueChanged += (s, e) =>
            {
                pendulumAngle = tbAngle.Value;
                lblAngle.Text = $"Начальный угол: {pendulumAngle:F0}°";
            };
            controlPanel.Controls.Add(tbAngle);
            yPos += 50;

            // Гравитация
            var lblGravity = new Label
            {
                Text = $"Гравитация: {gravity:F1} м/с²",
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblGravity);
            yPos += 25;

            tbGravity = new TrackBar
            {
                Location = new Point(10, yPos),
                Size = new Size(200, 45),
                Minimum = 1,
                Maximum = 200,
                Value = (int)(gravity * 10),
                TickFrequency = 20,
                BackColor = SystemColors.Window
            };
            tbGravity.ValueChanged += (s, e) =>
            {
                gravity = tbGravity.Value / 10f;
                lblGravity.Text = $"Гравитация: {gravity:F1} м/с²";
            };
            controlPanel.Controls.Add(tbGravity);
            yPos += 50;

            // Скорость анимации
            var lblSpeed = new Label
            {
                Text = $"Скорость: {timeScale:F1}x",
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblSpeed);
            yPos += 25;

            tbSpeed = new TrackBar
            {
                Location = new Point(10, yPos),
                Size = new Size(200, 45),
                Minimum = 1,
                Maximum = 50,
                Value = (int)(timeScale * 10),
                TickFrequency = 5,
                BackColor = SystemColors.Window
            };
            tbSpeed.ValueChanged += (s, e) =>
            {
                timeScale = tbSpeed.Value / 10f;
                lblSpeed.Text = $"Скорость: {timeScale:F1}x";
            };
            controlPanel.Controls.Add(tbSpeed);
            yPos += 50;

            // Затухание
            var lblDamping = new Label
            {
                Text = $"Затухание: {damping:F3}",
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblDamping);
            yPos += 25;

            tbDamping = new TrackBar
            {
                Location = new Point(10, yPos),
                Size = new Size(200, 45),
                Minimum = 900,
                Maximum = 1000,
                Value = (int)(damping * 1000),
                TickFrequency = 10,
                BackColor = SystemColors.Window
            };
            tbDamping.ValueChanged += (s, e) =>
            {
                damping = tbDamping.Value / 1000f;
                lblDamping.Text = $"Затухание: {damping:F3}";
            };
            controlPanel.Controls.Add(tbDamping);
            yPos += 50;

            // Чекбоксы
            cbTrail = new CheckBox
            {
                Text = "Показать траекторию (T)",
                Location = new Point(10, yPos),
                Size = new Size(200, 25),
                Checked = showTrail,
                BackColor = Color.Transparent
            };
            cbTrail.CheckedChanged += (s, e) => showTrail = cbTrail.Checked;
            controlPanel.Controls.Add(cbTrail);
            yPos += 30;

            cbPhysics = new CheckBox
            {
                Text = "Реалистичная физика",
                Location = new Point(10, yPos),
                Size = new Size(200, 25),
                Checked = true,
                BackColor = Color.Transparent
            };
            controlPanel.Controls.Add(cbPhysics);
            yPos += 30;

            // Кнопки
            btnStartStop = new Button
            {
                Text = "⏸ Пауза (Пробел)",
                Location = new Point(10, yPos),
                Size = new Size(200, 35),
                BackColor = Color.SteelBlue,
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat,
                Font = new Font("Arial", 10, FontStyle.Bold)
            };
            btnStartStop.Click += (s, e) => ToggleAnimation();
            controlPanel.Controls.Add(btnStartStop);
            yPos += 45;

            btnReset = new Button
            {
                Text = "🔄 Сброс (R)",
                Location = new Point(10, yPos),
                Size = new Size(95, 35),
                BackColor = Color.Goldenrod,
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat
            };
            btnReset.Click += (s, e) => ResetPendulum();
            controlPanel.Controls.Add(btnReset);

            btnClearTrail = new Button
            {
                Text = "Очистить след",
                Location = new Point(115, yPos),
                Size = new Size(95, 35),
                BackColor = Color.SlateGray,
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat
            };
            btnClearTrail.Click += (s, e) => InitializeTrail();
            controlPanel.Controls.Add(btnClearTrail);
            yPos += 45;

            // Точная настройка скорости
            var lblTimeScale = new Label
            {
                Text = "Точная скорость:",
                Location = new Point(10, yPos),
                AutoSize = true
            };
            controlPanel.Controls.Add(lblTimeScale);
            yPos += 25;

            nudTimeScale = new NumericUpDown
            {
                Location = new Point(10, yPos),
                Size = new Size(100, 25),
                Minimum = 0.1m,
                Maximum = 5.0m,
                Value = (decimal)timeScale,
                DecimalPlaces = 1,
                Increment = 0.1m,
                BackColor = SystemColors.Window
            };
            nudTimeScale.ValueChanged += (s, e) =>
            {
                timeScale = (float)nudTimeScale.Value;
                tbSpeed.Value = (int)(timeScale * 10);
                lblSpeed.Text = $"Скорость: {timeScale:F1}x";
            };
            controlPanel.Controls.Add(nudTimeScale);
            yPos += 40;

            // Информационная панель
            lblInfo = new Label
            {
                Text = "Параметры маятника:\n" +
                       "Угол: 0.0°\n" +
                       "Скорость: 0.0 рад/с\n" +
                       "Энергия: 0.0 Дж\n" +
                       "Период: 0.0 с",
                Location = new Point(10, yPos),
                Size = new Size(230, 120),
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.White,
                Padding = new Padding(10),
                Font = new Font("Consolas", 9)
            };
            controlPanel.Controls.Add(lblInfo);
            yPos += 130;

            // Информация о матрицах
            lblMatrixInfo = new Label
            {
                Text = "Матрица поворота R:\n[cosθ -sinθ 0]\n[sinθ  cosθ 0]\n[0     0    1]",
                Location = new Point(10, yPos),
                Size = new Size(230, 90),
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.White,
                Padding = new Padding(5),
                Font = new Font("Consolas", 8)
            };
            controlPanel.Controls.Add(lblMatrixInfo);

            this.Controls.Add(controlPanel);

            // Обработчики клавиатуры
            this.KeyPreview = true;
            this.KeyDown += MainForm_KeyDown;
        }

        private void InitializeTrail()
        {
            for (int i = 0; i < trail.Length; i++)
            {
                trail[i] = new Vector3H(0, 0, 0); // Пустой вектор
            }
            trailIndex = 0;
        }

        private void StartAnimation()
        {
            animationTimer = new Timer();
            animationTimer.Interval = 16; // ~60 FPS
            animationTimer.Tick += (s, e) =>
            {
                if (isRunning)
                {
                    UpdatePhysics();
                    UpdateMatrices();
                    UpdateTrail();
                    UpdateInfo();
                    this.Invalidate();
                }
            };
            animationTimer.Start();
        }

        private void UpdatePhysics()
        {
            // Уравнение движения маятника
            float angleRad = pendulumAngle * (float)Math.PI / 180f;

            if (cbPhysics.Checked)
            {
                // Реалистичная физика с затуханием
                float acceleration = -gravity / pendulumLength * (float)Math.Sin(angleRad);
                angularVelocity += acceleration * timeScale * 0.1f;
                angularVelocity *= damping;
                pendulumAngle += angularVelocity * timeScale * 10f;
            }
            else
            {
                // Простая синусоида для демонстрации
                pendulumAngle = 60f * (float)Math.Sin(Environment.TickCount * 0.001f * timeScale);
            }

            // Ограничение угла для стабильности
            if (pendulumAngle > 360) pendulumAngle -= 360;
            if (pendulumAngle < -360) pendulumAngle += 360;
        }

        private void UpdateTrail()
        {
            // Получаем позицию шара в однородных координатах
            Vector3H ballPosition = GetBallPositionHomogeneous();
            trail[trailIndex] = ballPosition;
            trailIndex = (trailIndex + 1) % trail.Length;
        }

        private Vector3H GetBallPositionHomogeneous()
        {
            // Создаем вектор конца маятника (0, L, 1) в однородных координатах
            Vector3H endPoint = new Vector3H(0, pendulumLength, 1);

            // Применяем матрицу вращения
            return rotationMatrix * endPoint;
        }

        private PointF GetBallPositionScreen()
        {
            // Получаем позицию в локальных координатах
            Vector3H localPos = GetBallPositionHomogeneous();

            // Преобразуем в мировые координаты (добавляем перенос)
            Vector3H worldPos = translationMatrix * localPos;

            // Конвертируем в PointF (деление на W происходит внутри ToPointF)
            return worldPos.ToPointF();
        }

        private void UpdateInfo()
        {
            float angleRad = pendulumAngle * (float)Math.PI / 180f;
            float potentialEnergy = gravity * pendulumLength * (1 - (float)Math.Cos(angleRad));
            float kineticEnergy = angularVelocity * angularVelocity * pendulumLength * 0.5f;
            float totalEnergy = potentialEnergy + kineticEnergy;
            float period = 2 * (float)Math.PI * (float)Math.Sqrt(pendulumLength / gravity);

            // Обновляем информацию о маятнике
            lblInfo.Text = $"Параметры маятника:\n" +
                          $"Угол: {pendulumAngle:F1}°\n" +
                          $"Скорость: {angularVelocity:F3} рад/с\n" +
                          $"Потенц. энергия: {potentialEnergy:F2} Дж\n" +
                          $"Кинет. энергия: {kineticEnergy:F2} Дж\n" +
                          $"Полная энергия: {totalEnergy:F2} Дж\n" +
                          $"Период: {period:F2} с";

            // Обновляем информацию о матрицах
            float cos = (float)Math.Cos(angleRad);
            float sin = (float)Math.Sin(angleRad);
            lblMatrixInfo.Text = $"Матрица поворота R:\n" +
                               $"[{cos:F2} {-sin:F2} 0]\n" +
                               $"[{sin:F2} {cos:F2} 0]\n" +
                               $"[0    0    1]\n" +
                               $"Точка подвеса T:\n" +
                               $"[{ClientSize.Width / 2f:F0}, {ClientSize.Height / 3f:F0}]";
        }

        private void DrawPendulum(Graphics g)
        {
            // Точка подвеса в мировых координатах
            PointF pivot = new PointF(ClientSize.Width / 2f, ClientSize.Height / 3f);

            // Позиция шара на экране (через матричные преобразования)
            PointF ballPos = GetBallPositionScreen();

            // Рисуем траекторию
            if (showTrail)
            {
                DrawTrail(g);
            }

            // Рисуем стержень
            using (Pen rodPen = new Pen(rodColor, 4f))
            {
                rodPen.EndCap = LineCap.Round;
                rodPen.StartCap = LineCap.Round;

                // Добавляем тень
                using (Pen shadowPen = new Pen(Color.FromArgb(50, 0, 0, 0), 5f))
                {
                    g.DrawLine(shadowPen, pivot.X + 2, pivot.Y + 2, ballPos.X + 2, ballPos.Y + 2);
                }

                // Основной стержень
                g.DrawLine(rodPen, pivot, ballPos);
            }

            // Рисуем шар
            DrawBall(g, ballPos);

            // Рисуем точку подвеса
            DrawPivot(g, pivot);

            // Рисуем декоративные элементы
            DrawDecorations(g, pivot);
        }

        private void DrawTrail(Graphics g)
        {
            using (Pen trailPen = new Pen(trailColor, 2f))
            {
                trailPen.LineJoin = LineJoin.Round;

                for (int i = 0; i < trail.Length - 1; i++)
                {
                    int nextIndex = (i + 1) % trail.Length;

                    // Пропускаем пустые точки
                    if (trail[i].W == 0 || trail[nextIndex].W == 0)
                        continue;

                    // Преобразуем локальные координаты траектории в экранные
                    Vector3H screenPos1 = translationMatrix * trail[i];
                    Vector3H screenPos2 = translationMatrix * trail[nextIndex];

                    PointF p1 = screenPos1.ToPointF();
                    PointF p2 = screenPos2.ToPointF();

                    // Градиентная прозрачность (старые точки более прозрачные)
                    int alpha = 50 + (200 * i / trail.Length);
                    trailPen.Color = Color.FromArgb(Math.Min(255, alpha), trailColor);

                    g.DrawLine(trailPen, p1, p2);
                }
            }
        }

        private void DrawBall(Graphics g, PointF center)
        {
            // Внешняя тень
            g.FillEllipse(Brushes.Black, center.X - ballRadius + 2, center.Y - ballRadius + 2,
                         ballRadius * 2, ballRadius * 2);

            // Основной шар с градиентом
            RectangleF ballRect = new RectangleF(center.X - ballRadius, center.Y - ballRadius,
                                                ballRadius * 2, ballRadius * 2);

            // Создаем градиент
            Color lightColor = Color.FromArgb(255,
                Math.Min(255, ballColor.R + 50),
                Math.Min(255, ballColor.G + 50),
                Math.Min(255, ballColor.B + 50));

            using (var ballBrush = new LinearGradientBrush(
                ballRect,
                lightColor,
                ballColor,
                LinearGradientMode.Vertical))
            {
                g.FillEllipse(ballBrush, ballRect);
            }

            // Обводка
            using (var borderPen = new Pen(Color.DarkRed, 2f))
            {
                g.DrawEllipse(borderPen, center.X - ballRadius, center.Y - ballRadius,
                             ballRadius * 2, ballRadius * 2);
            }

            // Блики
            using (var highlightBrush = new SolidBrush(Color.FromArgb(150, 255, 255, 255)))
            {
                g.FillEllipse(highlightBrush, center.X - ballRadius * 0.6f,
                             center.Y - ballRadius * 0.6f, ballRadius * 0.8f, ballRadius * 0.4f);
            }
        }

        private void DrawPivot(Graphics g, PointF center)
        {
            // Внешняя тень
            g.FillEllipse(Brushes.Black, center.X - pivotRadius + 1, center.Y - pivotRadius + 1,
                         pivotRadius * 2, pivotRadius * 2);

            // Основной диск с градиентом
            RectangleF pivotRect = new RectangleF(center.X - pivotRadius, center.Y - pivotRadius,
                                                 pivotRadius * 2, pivotRadius * 2);

            using (var pivotBrush = new LinearGradientBrush(
                pivotRect,
                Color.Gold,
                Color.Goldenrod,
                LinearGradientMode.Vertical))
            {
                g.FillEllipse(pivotBrush, pivotRect);
            }

            // Металлическая ободка
            using (var borderPen = new Pen(Color.DarkGoldenrod, 2f))
            {
                g.DrawEllipse(borderPen, center.X - pivotRadius, center.Y - pivotRadius,
                             pivotRadius * 2, pivotRadius * 2);
            }

            // Крепежный болт
            using (var boltBrush = new SolidBrush(Color.DarkGray))
            {
                g.FillEllipse(boltBrush, center.X - 3, center.Y - 3, 6, 6);
                g.DrawEllipse(Pens.Black, center.X - 3, center.Y - 3, 6, 6);
            }
        }

        private void DrawDecorations(Graphics g, PointF pivot)
        {
            // Фоновая сетка координат
            using (Pen gridPen = new Pen(Color.FromArgb(30, 100, 100, 100), 1f))
            {
                gridPen.DashStyle = DashStyle.Dash;

                int spacing = 50;
                int width = ClientSize.Width;
                int height = ClientSize.Height;

                // Вертикальные линии
                for (int x = (int)pivot.X % spacing; x < width; x += spacing)
                {
                    g.DrawLine(gridPen, x, 0, x, height);
                }

                // Горизонтальные линии
                for (int y = (int)pivot.Y % spacing; y < height; y += spacing)
                {
                    g.DrawLine(gridPen, 0, y, width, y);
                }
            }

            // Система координат маятника
            DrawCoordinateSystem(g, pivot);

            // Индикатор энергии
            DrawEnergyIndicator(g);
        }

        private void DrawCoordinateSystem(Graphics g, PointF center)
        {
            // Рисуем оси локальной системы координат маятника
            float axisLength = 50f;

            // Ось X (красная)
            Vector3H xAxisEnd = new Vector3H(axisLength, 0, 1);
            Vector3H xAxisTransformed = translationMatrix * (rotationMatrix * xAxisEnd);
            PointF xEnd = xAxisTransformed.ToPointF();

            using (Pen xPen = new Pen(Color.Red, 2f))
            {
                g.DrawLine(xPen, center, xEnd);
                // Стрелка
                DrawArrow(g, xPen, center, xEnd, "X");
            }

            // Ось Y (зеленая)
            Vector3H yAxisEnd = new Vector3H(0, axisLength, 1);
            Vector3H yAxisTransformed = translationMatrix * (rotationMatrix * yAxisEnd);
            PointF yEnd = yAxisTransformed.ToPointF();

            using (Pen yPen = new Pen(Color.Green, 2f))
            {
                g.DrawLine(yPen, center, yEnd);
                // Стрелка
                DrawArrow(g, yPen, center, yEnd, "Y");
            }
        }

        private void DrawArrow(Graphics g, Pen pen, PointF start, PointF end, string label)
        {
            // Рисуем стрелку
            float angle = (float)Math.Atan2(end.Y - start.Y, end.X - start.X);
            float arrowSize = 10f;

            PointF arrow1 = new PointF(
                end.X - arrowSize * (float)Math.Cos(angle - Math.PI / 6),
                end.Y - arrowSize * (float)Math.Sin(angle - Math.PI / 6)
            );
            PointF arrow2 = new PointF(
                end.X - arrowSize * (float)Math.Cos(angle + Math.PI / 6),
                end.Y - arrowSize * (float)Math.Sin(angle + Math.PI / 6)
            );

            g.DrawLine(pen, end, arrow1);
            g.DrawLine(pen, end, arrow2);

            // Подпись
            using (Font font = new Font("Arial", 10, FontStyle.Bold))
            using (SolidBrush brush = new SolidBrush(pen.Color))
            {
                g.DrawString(label, font, brush, end.X + 5, end.Y - 10);
            }
        }

        private void DrawEnergyIndicator(Graphics g)
        {
            float angleRad = pendulumAngle * (float)Math.PI / 180f;
            float potentialEnergy = gravity * pendulumLength * (1 - (float)Math.Cos(angleRad));
            float maxEnergy = gravity * pendulumLength * 2;

            int barWidth = 20;
            int barHeight = 200;
            int x = ClientSize.Width - 40;
            int y = 50;

            // Фон индикатора
            g.FillRectangle(Brushes.LightGray, x, y, barWidth, barHeight);
            g.DrawRectangle(Pens.DarkGray, x, y, barWidth, barHeight);

            // Заполненная часть (с проверкой на нулевую высоту)
            float fillHeight = barHeight * (potentialEnergy / maxEnergy);

            if (fillHeight > 0.5f)
            {
                RectangleF fillRect = new RectangleF(x, y + barHeight - fillHeight, barWidth, fillHeight);

                using (var energyBrush = new LinearGradientBrush(
                    fillRect,
                    Color.LimeGreen,
                    Color.Yellow,
                    LinearGradientMode.Vertical))
                {
                    g.FillRectangle(energyBrush, fillRect);
                }
            }

            // Подпись
            using (Font font = new Font("Arial", 9))
            using (Brush brush = new SolidBrush(Color.Black))
            {
                g.DrawString("Энергия", font, brush, x - 5, y - 20);
                g.DrawString($"{potentialEnergy:F1} Дж", font, brush, x - 30, y + barHeight + 10);
            }
        }

        private void MainForm_Paint(object sender, PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.AntiAlias;

            // Очистка фона
            using (var backgroundBrush = new SolidBrush(Color.FromArgb(240, 245, 255)))
            {
                g.FillRectangle(backgroundBrush, ClientRectangle);
            }

            // Рисуем маятник
            DrawPendulum(g);

            // Рисуем заголовок
            using (Font titleFont = new Font("Arial", 14, FontStyle.Bold))
            using (Brush titleBrush = new SolidBrush(Color.DarkBlue))
            {
                StringFormat format = new StringFormat();
                format.Alignment = StringAlignment.Center;
                g.DrawString("Маятник на Однородных Координатах", titleFont, titleBrush,
                           ClientSize.Width / 2, 20, format);

                // Подзаголовок с формулой
                using (Font subFont = new Font("Arial", 10))
                {
                    g.DrawString("Преобразование: P' = T × R × P, где P = [x, y, 1]ᵀ", subFont, titleBrush,
                               ClientSize.Width / 2, 45, format);
                }
            }
        }

        private void MainForm_KeyDown(object sender, KeyEventArgs e)
        {
            switch (e.KeyCode)
            {
                case Keys.Space:
                    ToggleAnimation();
                    break;

                case Keys.R:
                    ResetPendulum();
                    break;

                case Keys.T:
                    showTrail = !showTrail;
                    cbTrail.Checked = showTrail;
                    break;

                case Keys.Add:
                case Keys.Oemplus:
                    timeScale = Math.Min(5f, timeScale + 0.1f);
                    tbSpeed.Value = (int)(timeScale * 10);
                    nudTimeScale.Value = (decimal)timeScale;
                    UpdateSpeedLabel();
                    break;

                case Keys.Subtract:
                case Keys.OemMinus:
                    timeScale = Math.Max(0.1f, timeScale - 0.1f);
                    tbSpeed.Value = (int)(timeScale * 10);
                    nudTimeScale.Value = (decimal)timeScale;
                    UpdateSpeedLabel();
                    break;

                case Keys.F:
                    cbPhysics.Checked = !cbPhysics.Checked;
                    break;

                case Keys.C:
                    ChangeColors();
                    break;

                case Keys.M:
                    // Показать/скрыть матричную информацию
                    lblMatrixInfo.Visible = !lblMatrixInfo.Visible;
                    break;
            }

            UpdateInfo();
            this.Invalidate();
        }

        private void UpdateSpeedLabel()
        {
            foreach (Control control in controlPanel.Controls)
            {
                if (control is Label label && label.Text.StartsWith("Скорость:"))
                {
                    label.Text = $"Скорость: {timeScale:F1}x";
                    break;
                }
            }
        }

        private void ChangeColors()
        {
            Random rand = new Random();
            rodColor = Color.FromArgb(rand.Next(100, 256), rand.Next(100, 256), rand.Next(100, 256));
            ballColor = Color.FromArgb(rand.Next(100, 256), rand.Next(100, 256), rand.Next(100, 256));
            pivotColor = Color.FromArgb(rand.Next(100, 256), rand.Next(100, 256), rand.Next(100, 256));
        }

        private void ToggleAnimation()
        {
            isRunning = !isRunning;
            btnStartStop.Text = isRunning ? "⏸ Пауза (Пробел)" : "▶ Пуск (Пробел)";
            btnStartStop.BackColor = isRunning ? Color.SteelBlue : Color.ForestGreen;
        }

        private void ResetPendulum()
        {
            pendulumLength = 200f;
            pendulumAngle = 60f;
            angularVelocity = 0f;
            gravity = 9.8f;
            damping = 0.995f;
            timeScale = 1.0f;

            // Обновляем контролы
            tbLength.Value = (int)pendulumLength;
            tbAngle.Value = (int)pendulumAngle;
            tbGravity.Value = (int)(gravity * 10);
            tbDamping.Value = (int)(damping * 1000);
            tbSpeed.Value = (int)(timeScale * 10);
            nudTimeScale.Value = (decimal)timeScale;

            // Обновляем матрицы
            UpdateMatrices();

            // Обновляем метки
            UpdateSpeedLabel();

            InitializeTrail();
        }

        private void MainForm_Resize(object sender, EventArgs e)
        {
            if (controlPanel != null)
            {
                controlPanel.Height = this.ClientSize.Height - 20;
            }

            // При изменении размера окна обновляем матрицу переноса
            UpdateMatrices();
            this.Invalidate();
        }
    }
}