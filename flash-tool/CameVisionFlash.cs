using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO;
using System.Threading;
using System.Web.Script.Serialization;
using System.Reflection;
using System.Windows.Forms;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

[assembly: AssemblyTitle("CameVision Flash")]
[assembly: AssemblyProduct("CameVision Flash")]
[assembly: AssemblyCompany("Camemake")]
[assembly: AssemblyDescription("Camemake CameVision Flash 1.3.2")]
[assembly: AssemblyVersion("1.3.2.0")]
[assembly: AssemblyFileVersion("1.3.2.0")]

namespace Camemake
{
    static class Program
    {
        [STAThread]
        static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new FlashForm());
        }
    }

    sealed class FlashForm : Form
    {
        static readonly Color Came = Color.FromArgb(26, 111, 124);
        static readonly Color Pink = Color.FromArgb(232, 75, 138);
        static readonly Color PinkHot = Color.FromArgb(214, 61, 121);
        static readonly Color Ink = Color.FromArgb(34, 34, 34);
        static readonly Color Muted = Color.FromArgb(92, 92, 92);
        static readonly Color Line = Color.FromArgb(228, 221, 212);
        static readonly Color Paper = Color.FromArgb(244, 239, 232);
        static readonly Color Card = Color.White;
        static readonly Color Wash = Color.FromArgb(232, 243, 244);
        static readonly string[] StepEn = { "Board", "Image", "Setup", "Write", "Done" };
        static readonly string[] StepZh = { "板子", "镜像", "设置", "写入", "完成" };
        const string Release = "1.3.2";

        readonly string _root;
        readonly Catalog _catalog;
        readonly StepButton[] _steps = new StepButton[5];
        readonly Panel[] _pages = new Panel[5];
        readonly Label _heading;
        readonly Label _lead;
        readonly SoftButton _next;
        readonly SoftButton _lang;
        readonly FlowLayoutPanel _boardList;
        readonly FlowLayoutPanel _imageList;
        readonly Label _boardNote;
        readonly Label _imageNote;
        readonly Label _writeNote;
        readonly Label _doneNote;
        readonly TextBox _host;
        readonly ComboBox _time;
        readonly CheckBox _ssh;
        readonly TextBox _sshUser;
        readonly TextBox _sshPass;
        readonly CheckBox _wifi;
        readonly CheckBox _depth;
        readonly CheckBox _uvc;
        readonly CheckBox _app;
        readonly TextBox _ssid;
        readonly TextBox _wifiPass;
        SoftButton _wifiSearch;
        ListBox _wifiNets;
        Label _wifiFound;
        bool _zh;
        int _step;
        bool _manual;
        BoardSeen _seen = new BoardSeen();
        CatalogItem _picked;

        public FlashForm()
        {
            _root = FindRoot();
            _catalog = Catalog.Load(Path.Combine(AppDir(), "catalog", "products.json"));
            Text = "CameVision Flash 1.3.2";
            StartPosition = FormStartPosition.CenterScreen;
            FormBorderStyle = FormBorderStyle.FixedSingle;
            MaximizeBox = false;
            ClientSize = new Size(1080, 740);
            BackColor = Paper;
            Font = new Font("Segoe UI", 10f);
            ForeColor = Ink;
            DoubleBuffered = true;
            var logo = LoadLogo();
            if (logo != null)
            {
                using (var mark = new Bitmap(logo, new Size(32, 32)))
                    Icon = Icon.FromHandle(mark.GetHicon());
            }

            var header = new Panel { Dock = DockStyle.Top, Height = 78, BackColor = Card };
            header.Paint += (s, e) =>
            {
                using (var pen = new Pen(Line))
                    e.Graphics.DrawLine(pen, 0, header.Height - 1, header.Width, header.Height - 1);
            };
            if (logo != null)
            {
                header.Controls.Add(new PictureBox
                {
                    Image = logo,
                    SizeMode = PictureBoxSizeMode.Zoom,
                    Location = new Point(28, 20),
                    Size = new Size(210, 38),
                    BackColor = Card
                });
            }
            header.Controls.Add(new Label
            {
                Text = "CameVision Flash",
                Font = new Font("Segoe UI", 16f, FontStyle.Bold),
                ForeColor = Ink,
                BackColor = Card,
                AutoSize = true,
                Location = new Point(256, 14)
            });
            header.Controls.Add(new Label
            {
                Name = "developer",
                Text = "Developer  Camemake",
                Font = new Font("Segoe UI", 11f),
                ForeColor = Came,
                BackColor = Card,
                AutoSize = true,
                Location = new Point(258, 42)
            });
            var version = new Label
            {
                Name = "versionLabel",
                Text = Release,
                Font = new Font("Segoe UI", 12f, FontStyle.Bold),
                ForeColor = Came,
                BackColor = Card,
                AutoSize = true,
                Location = new Point(960, 28),
                Cursor = Cursors.Hand
            };
            version.Click += (s, e) =>
            {
                using (var changes = new ChangesForm(_zh))
                    changes.ShowDialog(this);
            };
            header.Controls.Add(version);

            var rail = new Panel { Dock = DockStyle.Left, Width = 268, BackColor = Card };
            rail.Paint += (s, e) =>
            {
                using (var pen = new Pen(Line))
                    e.Graphics.DrawLine(pen, rail.Width - 1, 0, rail.Width - 1, rail.Height);
            };
            rail.Controls.Add(new Label
            {
                Name = "stepsTitle",
                Text = "Setup steps",
                ForeColor = Pink,
                Font = new Font("Segoe UI", 13f, FontStyle.Bold),
                Location = new Point(28, 28),
                AutoSize = true,
                BackColor = Card
            });
            for (int i = 0; i < _steps.Length; i++)
            {
                int n = i;
                var button = new StepButton
                {
                    Font = new Font("Segoe UI", 12f),
                    Location = new Point(18, 72 + i * 54),
                    Size = new Size(232, 46),
                    Cursor = Cursors.Hand
                };
                button.Click += (s, e) => ShowStep(n);
                _steps[i] = button;
                rail.Controls.Add(button);
            }
            _lang = new SoftButton
            {
                Text = "中文",
                Tone = SoftTone.Ghost,
                Font = new Font("Segoe UI", 11f, FontStyle.Bold),
                Location = new Point(28, 600),
                Size = new Size(96, 36),
                Cursor = Cursors.Hand
            };
            _lang.Click += (s, e) => { _zh = !_zh; ApplyLang(); };
            rail.Controls.Add(_lang);
            var docs = new SoftButton
            {
                Name = "docsButton",
                Text = "Docs",
                Tone = SoftTone.Ghost,
                Font = new Font("Segoe UI", 11f, FontStyle.Bold),
                Location = new Point(136, 600),
                Size = new Size(96, 36),
                Cursor = Cursors.Hand
            };
            docs.Click += (s, e) =>
            {
                using (var wiki = new WikiForm(_zh))
                    wiki.ShowDialog(this);
            };
            rail.Controls.Add(docs);

            var main = new Panel { Dock = DockStyle.Fill, BackColor = Paper };
            _heading = new Label
            {
                Font = new Font("Segoe UI", 26f, FontStyle.Bold),
                ForeColor = Ink,
                AutoSize = false,
                Location = new Point(40, 28),
                Size = new Size(720, 44),
                BackColor = Paper
            };
            _lead = new Label
            {
                Font = new Font("Segoe UI", 11f),
                ForeColor = Muted,
                AutoSize = false,
                Location = new Point(42, 74),
                Size = new Size(720, 24),
                BackColor = Paper
            };
            main.Controls.Add(_heading);
            main.Controls.Add(_lead);

            _pages[0] = Page(out _boardList, out _boardNote);
            _pages[1] = Page(out _imageList, out _imageNote);
            _pages[2] = SetupPage(out _host, out _time, out _ssh, out _sshUser, out _sshPass, out _wifi, out _ssid, out _wifiPass, out _depth, out _uvc, out _app);
            _pages[3] = NotePage(out _writeNote);
            _pages[4] = NotePage(out _doneNote);
            foreach (var page in _pages)
            {
                page.Location = new Point(40, 112);
                page.Size = new Size(740, 460);
                main.Controls.Add(page);
            }

            _next = new SoftButton
            {
                Tone = SoftTone.Pink,
                Font = new Font("Segoe UI", 12f, FontStyle.Bold),
                Size = new Size(148, 44),
                Location = new Point(600, 590),
                Cursor = Cursors.Hand
            };
            _next.Click += (s, e) => Advance();
            main.Controls.Add(_next);

            Controls.Add(main);
            Controls.Add(rail);
            Controls.Add(header);
            _ssh.CheckedChanged += (s, e) =>
            {
                _sshUser.Enabled = _ssh.Checked;
                _sshPass.Enabled = _ssh.Checked;
            };
            _wifi.CheckedChanged += (s, e) =>
            {
                _ssid.Enabled = _wifi.Checked;
                _wifiPass.Enabled = _wifi.Checked;
                _wifiSearch.Enabled = _wifi.Checked;
                _wifiNets.Enabled = _wifi.Checked;
                SyncDepth();
                if (_wifi.Checked)
                    SearchWifi();
            };
            _ssid.TextChanged += (s, e) => SyncDepth();
            ApplyLang();
            ShowStep(0);
            Shown += (s, e) =>
            {
                StartHost();
                RefreshBoard();
            };
            var link = new System.Windows.Forms.Timer { Interval = 3000 };
            link.Tick += (s, e) => KeepPage();
            link.Start();
        }

        static Panel Page(out FlowLayoutPanel list, out Label note)
        {
            var page = new Panel { BackColor = Paper };
            list = new FlowLayoutPanel
            {
                FlowDirection = FlowDirection.TopDown,
                WrapContents = false,
                AutoScroll = true,
                Location = new Point(0, 8),
                Size = new Size(720, 390),
                BackColor = Paper
            };
            note = new Label
            {
                AutoSize = false,
                Location = new Point(2, 408),
                Size = new Size(700, 72),
                ForeColor = Muted,
                BackColor = Paper,
                Font = new Font("Segoe UI", 11f)
            };
            page.Controls.Add(list);
            page.Controls.Add(note);
            return page;
        }

        static Panel NotePage(out Label note)
        {
            var page = new Panel { BackColor = Paper };
            note = new Label
            {
                AutoSize = false,
                Location = new Point(0, 8),
                Size = new Size(700, 280),
                ForeColor = Ink,
                BackColor = Paper,
                Font = new Font("Segoe UI", 13f)
            };
            page.Controls.Add(note);
            return page;
        }

        Panel SetupPage(
            out TextBox host, out ComboBox time, out CheckBox ssh, out TextBox sshUser, out TextBox sshPass,
            out CheckBox wifi, out TextBox ssid, out TextBox wifiPass, out CheckBox depth, out CheckBox uvc, out CheckBox app)
        {
            var page = new Panel { BackColor = Paper, AutoScroll = true };
            int y = 4;
            page.Controls.Add(Lab("hostLabel", "Hostname", y));
            host = Box(180, y - 4, "camevision");
            page.Controls.Add(host);
            y += 48;
            page.Controls.Add(Lab("timeLabel", "Time", y));
            time = new ComboBox
            {
                DropDownStyle = ComboBoxStyle.DropDownList,
                Location = new Point(180, y - 4),
                Size = new Size(280, 28),
                FlatStyle = FlatStyle.Flat
            };
            time.Items.AddRange(new object[] { "China UTC+8", "UTC", "Japan UTC+9" });
            time.SelectedIndex = 0;
            page.Controls.Add(time);
            y += 52;
            ssh = Tick("sshBox", "SSH admin", y);
            page.Controls.Add(ssh);
            y += 36;
            page.Controls.Add(Lab("sshUserLabel", "SSH user", y));
            sshUser = Box(180, y - 4, "camevision");
            page.Controls.Add(sshUser);
            y += 42;
            page.Controls.Add(Lab("sshPassLabel", "SSH password", y));
            sshPass = Box(180, y - 4, "");
            sshPass.UseSystemPasswordChar = true;
            page.Controls.Add(sshPass);
            y += 40;
            page.Controls.Add(Hint("sshNote", "This user can sign in over SSH. Root gets the same password. On the board, /usr/bin/cv-admin opens a root shell. Files in /userdata stay after the power is removed.", y));
            y += 72;
            wifi = Tick("wifiBox", "Wi-Fi", y);
            page.Controls.Add(wifi);
            y += 36;
            page.Controls.Add(Lab("ssidLabel", "Network", y));
            ssid = Box(180, y - 4, "");
            ssid.Width = 220;
            page.Controls.Add(ssid);
            _wifiSearch = new SoftButton
            {
                Name = "wifiSearch",
                Text = "Search",
                Tone = SoftTone.Ghost,
                Location = new Point(412, y - 6),
                Size = new Size(110, 32),
                Enabled = false
            };
            _wifiSearch.Click += (s, e) => SearchWifi();
            page.Controls.Add(_wifiSearch);
            y += 40;
            _wifiNets = new ListBox
            {
                Location = new Point(180, y),
                Size = new Size(342, 112),
                Font = new Font("Segoe UI", 11f),
                BorderStyle = BorderStyle.FixedSingle,
                Enabled = false
            };
            _wifiNets.SelectedIndexChanged += (s, e) =>
            {
                if (_wifiNets.SelectedItem != null)
                    _ssid.Text = _wifiNets.SelectedItem.ToString();
            };
            page.Controls.Add(_wifiNets);
            y += 118;
            _wifiFound = Hint("wifiFound", "", y);
            page.Controls.Add(_wifiFound);
            y += 28;
            page.Controls.Add(Lab("wifiPassLabel", "Password", y));
            wifiPass = Box(180, y - 4, "");
            wifiPass.UseSystemPasswordChar = true;
            page.Controls.Add(wifiPass);
            y += 48;
            depth = Tick("depthBox", "Depth webcam (beta)", y);
            depth.Enabled = false;
            page.Controls.Add(depth);
            y += 28;
            page.Controls.Add(Hint("depthNote", "Beta. This stays off until a Wi-Fi network is entered. The camera then keeps a depth picture on that network. The links are in the release notes.", y));
            y += 72;
            app = Tick("appBox", "Phone app", y);
            app.Enabled = true;
            page.Controls.Add(app);
            y += 28;
            page.Controls.Add(Hint("appNote", "The phone is the host. Plug the camera into the phone with a USB cable. The picture follows the image you write: one camera, or each camera on a stereo image. The recording is written on the phone. Reboot the camera once after this write. The computer keeps its own connection.", y));
            y += 108;
            var ros = Tick("rosBox", "ROS over USB", y);
            ros.Enabled = false;
            page.Controls.Add(ros);
            y += 28;
            page.Controls.Add(Hint("rosNote", "Not in this version.", y));
            y += 36;
            uvc = Tick("uvcBox", "UVC", y);
            page.Controls.Add(uvc);
            y += 28;
            page.Controls.Add(Hint("uvcNote", "Beta. The computer sees a USB camera instead of the programming connection. Which cameras appear depends on the image you write. A single-camera image shows one camera. A stereo image shows each camera. Depth appears only when that image includes a depth picture.", y));
            y += 96;
            sshUser.Enabled = false;
            sshPass.Enabled = false;
            ssid.Enabled = false;
            wifiPass.Enabled = false;
            depth.Enabled = false;
            return page;
        }

        void SyncDepth()
        {
            bool on = _wifi.Checked && _ssid.Text.Trim().Length > 0;
            _depth.Enabled = on;
            if (!on)
                _depth.Checked = false;
        }

        static Label Lab(string name, string text, int y)
        {
            return new Label
            {
                Name = name,
                Text = text,
                AutoSize = true,
                Location = new Point(0, y),
                ForeColor = Ink,
                BackColor = Paper,
                Font = new Font("Segoe UI", 11f)
            };
        }

        static TextBox Box(int x, int y, string text)
        {
            return new TextBox
            {
                Location = new Point(x, y),
                Size = new Size(280, 28),
                Text = text,
                BorderStyle = BorderStyle.FixedSingle,
                Font = new Font("Segoe UI", 11f)
            };
        }

        static CheckBox Tick(string name, string text, int y)
        {
            return new CheckBox
            {
                Name = name,
                Text = text,
                AutoSize = true,
                Location = new Point(0, y),
                BackColor = Paper,
                ForeColor = Ink,
                Font = new Font("Segoe UI", 11f)
            };
        }

        static Label Hint(string name, string text, int y)
        {
            return new Label
            {
                Name = name,
                Text = text,
                AutoSize = true,
                MaximumSize = new Size(500, 0),
                Location = new Point(22, y),
                ForeColor = Muted,
                BackColor = Paper,
                Font = new Font("Segoe UI", 10f)
            };
        }

        void ShowStep(int step)
        {
            _step = step;
            for (int i = 0; i < _pages.Length; i++)
                _pages[i].Visible = i == step;
            _heading.Text = Heading(step);
            _lead.Text = Lead(step);
            PaintSteps();
            PaintNext();
            if (step == 3)
                _writeNote.Text = WriteText();
            if (step == 4)
                _doneNote.Text = DoneText();
        }

        string Heading(int step)
        {
            string[] en =
            {
                "Connected camera",
                "Image",
                "Setup",
                "Write",
                "Finished"
            };
            string[] zh =
            {
                "已连接的相机",
                "镜像",
                "设置",
                "写入",
                "完成"
            };
            return _zh ? zh[step] : en[step];
        }

        string Lead(int step)
        {
            string[] en =
            {
                "The camera uses ADB. Next chooses the image.",
                "The matching image is selected. You can change it.",
                "Options for the image you chose.",
                "Writes the image and these settings.",
                "Open the page."
            };
            string[] zh =
            {
                "相机使用 ADB。下一步选择镜像。",
                "已选中对应镜像。可以更改。",
                "这是所选镜像的设置。",
                "写入镜像和这些设置。",
                "打开页面。"
            };
            if (step == 2 && _picked != null)
                return _picked.Title(_zh);
            return _zh ? zh[step] : en[step];
        }

        void PaintSteps()
        {
            for (int i = 0; i < _steps.Length; i++)
            {
                _steps[i].Text = (_zh ? StepZh[i] : StepEn[i]);
                _steps[i].Selected = i == _step;
            }
        }

        void PaintNext()
        {
            if (_step < 3)
                _next.Text = _zh ? "下一步" : "Next";
            else if (_step == 3)
                _next.Text = _zh ? "写入" : "Write";
            else
                _next.Text = _zh ? "打开页面" : "Open page";
            _next.Enabled = CanAdvance();
        }

        bool CanAdvance()
        {
            if (_step == 0)
                return OneBoard();
            if (_step == 1)
                return _picked != null;
            if (_step == 2)
                return SetupReady();
            if (_step == 3)
                return _picked != null && _seen.Maskrom && _seen.AdbSerials.Count == 0;
            return _seen.AdbSerials.Count == 1;
        }

        bool SetupReady()
        {
            if (_ssh.Checked && _sshPass.Text.Length == 0)
                return false;
            if (_wifi.Checked && _ssid.Text.Trim().Length == 0)
                return false;
            return true;
        }

        bool OneBoard()
        {
            if (_seen.AdbSerials.Count > 1)
                return false;
            return _seen.AdbSerials.Count == 1 || _seen.Maskrom || _seen.Loader;
        }

        CatalogItem Match()
        {
            return _picked;
        }

        CatalogItem Confirmed()
        {
            if (_seen.Identity == null)
                return null;
            return _catalog.Find(_seen.Identity.Product, _seen.Identity.Configuration);
        }

        void Advance()
        {
            if (!CanAdvance())
                return;
            if (_step < 3)
                ShowStep(_step + 1);
            else if (_step == 3)
                BeginFullWrite();
            else if (_step == 4)
                OpenPage();
        }

        void OpenPage()
        {
            if (_seen.AdbSerials.Count != 1)
                return;
            string adb = HostTool(_root, "adb.exe");
            if (adb == null)
                return;
            Process.Start(new ProcessStartInfo
            {
                FileName = adb,
                Arguments = "-s " + _seen.AdbSerials[0] + " forward tcp:8081 tcp:8081",
                CreateNoWindow = true,
                UseShellExecute = false
            });
            Process.Start("http://127.0.0.1:8081/");
        }

        void ApplyLang()
        {
            _lang.Text = _zh ? "English" : "中文";
            SetText("developer", _zh ? "开发者  Camemake" : "Developer  Camemake");
            SetText("stepsTitle", _zh ? "步骤" : "Setup steps");
            SetText("hostLabel", _zh ? "主机名" : "Hostname");
            SetText("timeLabel", _zh ? "时间" : "Time");
            SetText("sshBox", _zh ? "SSH 管理员" : "SSH admin");
            SetText("sshNote", _zh
                ? "这个用户可以通过 SSH 登录。root 使用同一个密码。在板上，/usr/bin/cv-admin 会打开 root 终端。放在 /userdata 里的文件，断电之后还在。"
                : "This user can sign in over SSH. Root gets the same password. On the board, /usr/bin/cv-admin opens a root shell. Files in /userdata stay after the power is removed.");
            SetText("sshUserLabel", _zh ? "SSH 用户" : "SSH user");
            SetText("sshPassLabel", _zh ? "SSH 密码" : "SSH password");
            SetText("wifiBox", "Wi-Fi");
            SetText("ssidLabel", _zh ? "网络" : "Network");
            if (_wifiSearch != null)
                _wifiSearch.Text = _zh ? "搜索" : "Search";
            SetText("docsButton", _zh ? "资料" : "Docs");
            SetText("wifiPassLabel", _zh ? "密码" : "Password");
            SetText("depthBox", _zh ? "深度网络摄像头（测试）" : "Depth webcam (beta)");
            SetText("depthNote", _zh
                ? "测试功能。填写了 Wi-Fi 网络之后才能打开。打开后，相机会在这个网络上一直提供深度画面。链接写在版本说明里。"
                : "Beta. This stays off until a Wi-Fi network is entered. The camera then keeps a depth picture on that network. The links are in the release notes.");
            SetText("appBox", _zh ? "手机应用" : "Phone app");
            SetText("appNote", _zh
                ? "手机作为主机。画面跟你写入的镜像一致。一路相机是一路画面，双路镜像是每一路相机。写入后把相机重启一次。电脑自己的连接还在。"
                : "The phone is the host. Plug the camera into the phone with a USB cable. The picture follows the image you write: one camera, or each camera on a stereo image. The recording is written on the phone. Reboot the camera once after this write. The computer keeps its own connection.");
            SetText("rosBox", _zh ? "USB 上的 ROS" : "ROS over USB");
            SetText("rosNote", _zh ? "此版本没有。" : "Not in this version.");
            SetText("uvcBox", "UVC");
            SetText("uvcNote", _zh
                ? "测试版。电脑把相机当成 USB 相机，不再走编程连接。出现哪些相机，由你写入的镜像决定。一路相机镜像只出现一路。双路镜像每一路各出现一次。只有镜像里带深度时，才会多一路深度。"
                : "Beta. The computer sees a USB camera instead of the programming connection. Which cameras appear depends on the image you write. A single-camera image shows one camera. A stereo image shows each camera. Depth appears only when that image includes a depth picture.");
            FillBoard();
            FillImage();
            ShowStep(_step);
        }

        void SetText(string name, string text)
        {
            var found = Controls.Find(name, true);
            if (found.Length > 0)
                found[0].Text = text;
        }

        void StartHost()
        {
            string adb = HostTool(_root, "adb.exe");
            if (adb != null)
                Detector.Run(adb, "start-server");
            InstallLocal();
            KeepPage();
        }

        void InstallLocal()
        {
            string package = Path.Combine(_root, "build", "Camevision_EGO_V1.1");
            if (!Directory.Exists(Path.Combine(package, "tools")))
                package = _root;
            string py = Path.Combine(package, "host", "python", "python.exe");
            string script = Path.Combine(package, "tools", "cv_ego_flash_host.py");
            if (!File.Exists(py) || !File.Exists(script))
                return;
            var proc = new Process();
            proc.StartInfo.FileName = py;
            proc.StartInfo.Arguments = "\"" + script + "\"";
            proc.StartInfo.WorkingDirectory = package;
            proc.StartInfo.UseShellExecute = false;
            proc.StartInfo.CreateNoWindow = true;
            proc.StartInfo.EnvironmentVariables["CAMEVISION_EGO_ROOT"] = package;
            try
            {
                proc.StartInfo.EnvironmentVariables.Remove("PYTHONHOME");
                proc.StartInfo.EnvironmentVariables.Remove("PYTHONPATH");
            }
            catch (Exception)
            {
            }
            try
            {
                proc.Start();
            }
            catch (Exception)
            {
            }
        }

        bool _pageOpened;

        void KeepPage()
        {
            string adb = HostTool(_root, "adb.exe");
            if (adb == null)
                return;
            string text = Detector.Run(adb, "devices");
            string serial = "";
            int count = 0;
            foreach (string raw in text.Split('\n'))
            {
                string[] parts = raw.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length >= 2 && parts[1] == "device")
                {
                    count++;
                    serial = parts[0];
                }
            }
            if (count != 1)
                return;
            string forwards = Detector.Run(adb, "forward --list");
            if (forwards.IndexOf(serial + " tcp:8081 tcp:8081", StringComparison.Ordinal) < 0)
                Detector.Run(adb, "-s " + serial + " forward tcp:8081 tcp:8081");
            if (!_pageOpened)
            {
                _pageOpened = true;
                try
                {
                    Process.Start("http://127.0.0.1:8081/");
                }
                catch (Exception)
                {
                }
            }
        }

        void RefreshBoard()
        {
            _boardNote.Text = _zh ? "正在检查 USB…" : "Checking USB…";
            string root = _root;
            var thread = new Thread(() =>
            {
                BoardSeen seen = Detector.Look(root);
                BeginInvoke(new Action(() =>
                {
                    _seen = seen;
                    var confirmed = Confirmed();
                    if (!_manual)
                        _picked = confirmed;
                    FillBoard();
                    FillImage();
                    if (_step == 3)
                        _writeNote.Text = WriteText();
                    if (_step == 4)
                        _doneNote.Text = DoneText();
                    PaintNext();
                }));
            });
            thread.IsBackground = true;
            thread.Start();
        }

        void FillBoard()
        {
            _boardList.Controls.Clear();
            var confirmed = Confirmed();
            if (_seen.AdbSerials.Count > 1)
                _boardNote.Text = _zh ? "只连接一台相机。" : "Leave one camera connected.";
            else if (_seen.AdbSerials.Count == 1 && confirmed != null)
                _boardNote.Text = (_zh ? "找到 " : "Found ") + _seen.AdbSerials[0] + ".";
            else if (_seen.AdbSerials.Count == 1)
                _boardNote.Text = (_zh ? "已连接 " : "Connected ") + _seen.AdbSerials[0] + ".";
            else if (_seen.Maskrom || _seen.Loader)
                _boardNote.Text = _zh ? "相机正在等待写入。" : "The camera is waiting to be written.";
            else if (!_seen.HaveAdb || !_seen.HaveTool)
                _boardNote.Text = _zh ? "缺少 USB 工具。" : "USB tools are missing.";
            else
                _boardNote.Text = _zh ? "连接一台相机。" : "Connect one camera.";
            if (!OneBoard() || _seen.AdbSerials.Count > 1)
                return;
            string title = confirmed != null ? confirmed.Title(_zh) : "CameVision";
            string detail = _seen.AdbSerials.Count == 1 ? _seen.AdbSerials[0] : (_zh ? "等待写入" : "Waiting to be written");
            _boardList.Controls.Add(new ChoiceRow(title, detail, true, confirmed != null ? (_zh ? "已找到" : "Found") : "", confirmed != null));
        }

        void FillImage()
        {
            _imageList.Controls.Clear();
            var confirmed = Confirmed();
            if (_picked == null)
                _imageNote.Text = _zh ? "选择镜像。" : "Choose the image.";
            else if (confirmed != null && !_manual && _picked.ConfigurationId == confirmed.ConfigurationId)
                _imageNote.Text = _zh ? "已选中对应镜像。可以更改。" : "Matching image selected. You can change it.";
            else
                _imageNote.Text = _zh ? "已手动选择。可以更改。" : "Chosen by hand. You can change it.";
            if (_picked != null && _picked.Beta)
                _imageNote.Text = _imageNote.Text + "\n" + (_zh ? _picked.NoteZh : _picked.NoteEn);
            foreach (var item in _catalog.All())
            {
                var choice = item;
                bool picked = _picked != null && _picked.ConfigurationId == choice.ConfigurationId && _picked.ProductId == choice.ProductId;
                bool isConfirmed = confirmed != null && confirmed.ConfigurationId == choice.ConfigurationId && confirmed.ProductId == choice.ProductId;
                string state = isConfirmed ? (_zh ? "对应" : "Match") : "";
                string detail = choice.Beta ? (_zh ? choice.NoteZh : choice.NoteEn) : "";
                var row = new ChoiceRow(choice.Title(_zh), detail, picked, state, isConfirmed);
                row.Click += (s, e) =>
                {
                    _picked = choice;
                    _manual = true;
                    FillImage();
                    PaintNext();
                };
                _imageList.Controls.Add(row);
            }
        }

        string WriteText()
        {
            var item = Match();
            if (item == null)
                return _zh ? "先选择相机。" : "Choose a camera first.";
            string beta = item.Beta ? "\n\n" + (_zh ? item.NoteZh : item.NoteEn) : "";
            if (_seen.AdbSerials.Count == 1)
                return item.Title(_zh) + "\n\n" + (_zh
                    ? "这台相机开着，现在不能整套写入。按住 BOOT，点一下 RESET，继续按住 BOOT，直到这台相机准备好被写入。"
                    : "This camera is on, so a full image write cannot start. Hold BOOT, tap RESET, and keep holding BOOT until the camera is ready to be written.") + beta;
            if (_seen.Maskrom || _seen.Loader)
                return item.Title(_zh) + "\n\n" + (_zh
                    ? "写入镜像、名称、时钟、SSH 和 Wi-Fi。" + (_uvc.Checked ? " 然后电脑看到这个镜像里的 USB 相机。" : "") + (_depth.Checked ? " 深度网络摄像头保持打开。" : "")
                    : "Writes the image, name, clock, SSH, and Wi-Fi." + (_uvc.Checked ? " Then the computer sees the USB cameras from this image." : "") + (_depth.Checked ? " Depth webcam stays on." : "")) + beta;
            return _zh ? "连接一台等待写入的相机。" : "Connect a camera that is waiting to be written.";
        }

        void BeginFullWrite()
        {
            var fresh = Detector.Look(_root);
            if (fresh.AdbSerials.Count > 0 || !fresh.Maskrom || _picked == null)
            {
                _seen = fresh;
                _writeNote.Text = WriteText();
                PaintNext();
                return;
            }
            if (_ssh.Checked && _sshPass.Text.Length == 0)
            {
                _writeNote.Text = _zh ? "填写 SSH 密码。" : "Enter the SSH password.";
                return;
            }
            if (_wifi.Checked && _ssid.Text.Trim().Length == 0)
            {
                _writeNote.Text = _zh ? "选择 Wi-Fi。" : "Choose a Wi-Fi network.";
                return;
            }
            string sensor = _picked.Folder ?? "";
            string script = _picked.Flash ?? "";
            if (sensor.Length == 0 || script.Length == 0)
            {
                _writeNote.Text = _zh ? "这个镜像还没有放进软件包。" : "This image is not in the package yet.";
                return;
            }
            string dir = Path.Combine(_root, "build", "Camevision_EGO_V1.1", "sensors", sensor);
            string py = Path.Combine(dir, "tools", script);
            if (!File.Exists(py))
            {
                _writeNote.Text = _zh ? "这个镜像还没有放进软件包。" : "This image is not in the package yet.";
                return;
            }
            string host = _host.Text.Trim();
            if (host.Length == 0)
                host = "camevision";
            string tz = TzValue(_time.SelectedIndex);
            bool sshOn = _ssh.Checked;
            string sshUser = _sshUser.Text.Trim();
            if (sshUser.Length == 0)
                sshUser = "camevision";
            string sshPass = _sshPass.Text;
            bool wifiOn = _wifi.Checked;
            string ssid = _ssid.Text.Trim();
            string wifiPass = _wifiPass.Text;
            bool depthOn = _depth.Checked && wifiOn && ssid.Length > 0;
            bool uvcOn = _uvc.Checked;
            bool appOn = _app.Checked;
            string root = _root;
            bool zh = _zh;
            string utc = DateTime.UtcNow.ToString("yyyy-MM-dd HH:mm:ss", System.Globalization.CultureInfo.InvariantCulture);
            _writeNote.Text = zh ? "正在写入。" : "Writing.";
            _next.Enabled = false;
            var thread = new Thread(() =>
            {
                int code = RunFlash(py, dir, root);
                if (code != 0)
                {
                    Say(zh ? "写入失败。" : "Write failed.");
                    return;
                }
                BeginInvoke(new Action(InstallLocal));
                Say(zh ? "正在写入设置。" : "Writing settings.");
                string serial = WaitSerial(root, 240);
                if (serial.Length == 0)
                {
                    Say(zh ? "镜像已写入。相机没有回来。" : "Image written. The camera did not come back.");
                    return;
                }
                string err = ApplySettings(root, serial, host, tz, utc, sshOn, sshUser, sshPass, wifiOn, ssid, wifiPass, depthOn, uvcOn, appOn);
                if (err.Length == 0 && uvcOn)
                    Say(zh ? "UVC 已打开。电脑看到的是这个镜像里的 USB 相机。" : "UVC is on. The computer sees the USB cameras from this image.");
                else if (err.Length == 0 && appOn)
                    Say(zh ? "手机连接已写入。把相机重启一次。" : "The phone connection is installed. Reboot the camera once.");
                else
                    Say(err.Length == 0 ? (zh ? "写入完成。" : "Written.") : err);
            });
            thread.IsBackground = true;
            thread.Start();
        }

        void Say(string text)
        {
            BeginInvoke(new Action(() => _writeNote.Text = text));
        }

        static int RunFlash(string py, string dir, string root)
        {
            string python = Path.Combine(root, "build", "Camevision_EGO_V1.1", "host", "python", "python.exe");
            if (!File.Exists(python))
                python = Path.Combine(root, "host", "python", "python.exe");
            if (!File.Exists(python))
                python = "python";
            var proc = new Process();
            proc.StartInfo.FileName = python;
            proc.StartInfo.Arguments = "\"" + py + "\"";
            proc.StartInfo.WorkingDirectory = dir;
            proc.StartInfo.UseShellExecute = false;
            proc.StartInfo.CreateNoWindow = true;
            proc.StartInfo.EnvironmentVariables["CAMEVISION_EGO_ROOT"] = dir;
            proc.StartInfo.EnvironmentVariables["CAMEVISION_ADB"] = Path.Combine(root, "build", "Camevision_EGO_V1.1", "host", "adb.exe");
            proc.StartInfo.EnvironmentVariables["CAMEVISION_UPGRADE_TOOL"] = Path.Combine(root, "build", "Camevision_EGO_V1.1", "host", "upgrade_tool.exe");
            proc.Start();
            proc.WaitForExit();
            return proc.ExitCode;
        }

        static string WaitSerial(string root, int seconds)
        {
            string adb = HostTool(root, "adb.exe");
            if (adb == null)
                return "";
            var start = DateTime.UtcNow;
            while ((DateTime.UtcNow - start).TotalSeconds < seconds)
            {
                Thread.Sleep(3000);
                string text = Detector.Run(adb, "devices");
                foreach (string raw in text.Split('\n'))
                {
                    string[] parts = raw.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    if (parts.Length >= 2 && parts[1] == "device")
                        return parts[0];
                }
            }
            return "";
        }

        static string TzValue(int index)
        {
            if (index == 1)
                return "UTC-0";
            if (index == 2)
                return "UTC-9";
            return "UTC-8";
        }

        const string AdminElf =
            "f0VMRgIBAQAAAAAAAAAAAAIAtwABAAAAeABAAAAAAABAAAAAAAAAAAAAAAAAAAAAAAAAAEAAOAAB"
            + "AAAAAAAAAAEAAAAFAAAAAAAAAAAAAAAAAEAAAAAAAAAAQAAAAAAA1AAAAAAAAADUAAAAAAAAAAAQ"
            + "AAAAAAAAAACA0gEAgNICAIDSqBKA0gEAANQAAIDSAQCA0gIAgNJoEoDSAQAA1OBFjNIgza3y4GXO"
            + "8gAN4PLgDx/44AMAkeEDH6riAx+qqBuA0gEAANTgD4DSqAuA0gEAANQ=";

        const string KeepSerialPy =
            "import json, os\n"
            + "serial = open('/tmp/cv-serial.txt', encoding='utf-8').read().strip()\n"
            + "path = '/userdata/camevision/board.json'\n"
            + "os.makedirs('/userdata/camevision', exist_ok=True)\n"
            + "data = {}\n"
            + "if os.path.isfile(path):\n"
            + "    try:\n"
            + "        data = json.load(open(path, encoding='utf-8'))\n"
            + "    except Exception:\n"
            + "        data = {}\n"
            + "have = str(data.get('serial') or '')\n"
            + "if have and have != serial:\n"
            + "    print('CV_SERIAL_KEPT ' + have)\n"
            + "else:\n"
            + "    data['serial'] = serial\n"
            + "    tmp = path + '.tmp'\n"
            + "    with open(tmp, 'w', encoding='utf-8') as fh:\n"
            + "        json.dump(data, fh)\n"
            + "    os.replace(tmp, path)\n"
            + "    print('CV_SERIAL_OK ' + serial)\n";

        const string DepthLinkPy =
            "import json, os\n"
            + "path = '/userdata/camevision/viewer.json'\n"
            + "os.makedirs('/userdata/camevision', exist_ok=True)\n"
            + "data = {}\n"
            + "if os.path.isfile(path):\n"
            + "    try:\n"
            + "        data = json.load(open(path, encoding='utf-8'))\n"
            + "    except Exception:\n"
            + "        data = {}\n"
            + "if not isinstance(data, dict):\n"
            + "    data = {}\n"
            + "ssid = open('/tmp/cv-ssid.txt', encoding='utf-8').read().strip()\n"
            + "depth = open('/tmp/cv-depth.txt', encoding='utf-8').read().strip() == '1'\n"
            + "if ssid:\n"
            + "    data['wifi_ssid'] = ssid\n"
            + "data['depth_rtsp'] = bool(depth and ssid)\n"
            + "tmp = path + '.tmp'\n"
            + "with open(tmp, 'w', encoding='utf-8') as fh:\n"
            + "    json.dump(data, fh)\n"
            + "os.replace(tmp, path)\n"
            + "print('CV_DEPTH_OK')\n";

        static string ApplySettings(string root, string serial, string host, string tz, string utc, bool sshOn, string sshUser, string sshPass, bool wifiOn, string ssid, string wifiPass, bool depthOn, bool uvcOn, bool appOn)
        {
            string adb = HostTool(root, "adb.exe");
            if (adb == null)
                return "USB tools are missing.";
            host = CleanName(host);
            sshUser = CleanName(sshUser);
            string dir = Path.Combine(Path.GetTempPath(), "cv-flash-setup");
            Directory.CreateDirectory(dir);
            File.WriteAllText(Path.Combine(dir, "hostname"), host + "\n");
            File.WriteAllText(Path.Combine(dir, "time.conf"), "TZ=" + tz + "\n");
            string wpa = "ctrl_interface=/var/run/wpa_supplicant\nupdate_config=0\nap_scan=1\n\n";
            if (wifiOn)
            {
                string escSsid = ssid.Replace("\\", "\\\\").Replace("\"", "\\\"");
                string escPsk = wifiPass.Replace("\\", "\\\\").Replace("\"", "\\\"");
                wpa += "network={\n\tssid=\"" + escSsid + "\"\n\tpsk=\"" + escPsk + "\"\n\tkey_mgmt=WPA-PSK\n\tproto=RSN\n\tpairwise=CCMP\n\tgroup=CCMP\n\tpriority=10\n\tscan_ssid=1\n}\n";
            }
            File.WriteAllText(Path.Combine(dir, "wpa.conf"), wpa.Replace("\r\n", "\n"));
            File.WriteAllBytes(Path.Combine(dir, "cv-admin"), Convert.FromBase64String(AdminElf));
            File.WriteAllText(Path.Combine(dir, "ssh.txt"), sshOn ? sshUser + "\n" + sshPass + "\n" : "\n");
            File.WriteAllText(Path.Combine(dir, "uvc.txt"), uvcOn ? "1\n" : "0\n");
            File.WriteAllText(Path.Combine(dir, "depth.txt"), depthOn ? "1\n" : "0\n");
            File.WriteAllText(Path.Combine(dir, "ssid.txt"), (wifiOn ? ssid : "") + "\n");
            File.WriteAllText(Path.Combine(dir, "depth.py"), DepthLinkPy);
            string sh = "#!/bin/sh\n"
                + "mount -o remount,rw / 2>/dev/null || true\n"
                + "h=$(cat /tmp/cv-hostname)\n"
                + "printf '%s\\n' \"$h\" > /etc/hostname\n"
                + "hostname \"$h\"\n"
                + "cp /tmp/cv-time.conf /userdata/ego-time.conf\n"
                + ". /userdata/ego-time.conf\n"
                + "export TZ\n"
                + "date -u -s '" + utc + "'\n"
                + "hwclock -w 2>/dev/null || true\n"
                + "user=$(sed -n '1p' /tmp/cv-ssh.txt)\n"
                + "pass=$(sed -n '2p' /tmp/cv-ssh.txt)\n"
                + "if [ -n \"$user\" ]; then\n"
                + "  mount -o remount,rw / || { echo CV_RW_FAIL; exit 1; }\n"
                + "  mkdir -p \"/userdata/home/$user\" /userdata/camevision\n"
                + "  id \"$user\" >/dev/null 2>&1 || adduser -D -h \"/userdata/home/$user\" -s /bin/sh \"$user\" || { echo CV_USER_FAIL; exit 1; }\n"
                + "  printf '%s:%s\\n' \"$user\" \"$pass\" | busybox chpasswd -c sha512 || { echo CV_PASS_FAIL; exit 1; }\n"
                + "  printf 'root:%s\\n' \"$pass\" | busybox chpasswd -c sha512 || { echo CV_ROOT_FAIL; exit 1; }\n"
                + "  adduser \"$user\" wheel >/dev/null 2>&1 || true\n"
                + "  if [ -f /tmp/cv-admin ]; then\n"
                + "    cp /tmp/cv-admin /usr/bin/cv-admin\n"
                + "    chown root:wheel /usr/bin/cv-admin\n"
                + "    chmod 4750 /usr/bin/cv-admin\n"
                + "  fi\n"
                + "  if [ -f /etc/ssh/sshd_config ]; then\n"
                + "    if grep -q '^PermitRootLogin' /etc/ssh/sshd_config; then\n"
                + "      sed -i 's/^PermitRootLogin.*/PermitRootLogin yes/' /etc/ssh/sshd_config\n"
                + "    else\n"
                + "      echo 'PermitRootLogin yes' >> /etc/ssh/sshd_config\n"
                + "    fi\n"
                + "    if grep -q '^PasswordAuthentication' /etc/ssh/sshd_config; then\n"
                + "      sed -i 's/^PasswordAuthentication.*/PasswordAuthentication yes/' /etc/ssh/sshd_config\n"
                + "    else\n"
                + "      echo 'PasswordAuthentication yes' >> /etc/ssh/sshd_config\n"
                + "    fi\n"
                + "  fi\n"
                + "  if [ -f /etc/init.d/S50sshd ] && ! grep -q cv-ssh-keys /etc/init.d/S50sshd; then\n"
                + "    sed -i '/ssh-keygen -A/i\\\n"
                + "\t# cv-ssh-keys: first boot is read-only until the host keys exist\\\n"
                + "\tif [ ! -s /etc/ssh/ssh_host_ed25519_key ]; then\\\n"
                + "\t\tmount -o remount,rw / 2>/dev/null || true\\\n"
                + "\tfi' /etc/init.d/S50sshd\n"
                + "  fi\n"
                + "  printf 'user %s\\n' \"$user\" > /userdata/camevision/admin.conf\n"
                + "  chown -R \"$user\" \"/userdata/home/$user\" 2>/dev/null || true\n"
                + "  /usr/bin/ssh-keygen -A\n"
                + "  sync\n"
                + "  /etc/init.d/S50sshd restart 2>/dev/null || /etc/init.d/S50sshd start\n"
                + "  echo CV_USER_OK\n"
                + "else\n"
                + "  /etc/init.d/S50sshd stop 2>/dev/null || true\n"
                + "fi\n"
                + "if grep -q 'ssid=' /tmp/cv-wpa.conf; then\n"
                + "  cp /tmp/cv-wpa.conf /userdata/wpa_camevision.conf\n"
                + "  sh /userdata/camevision-wifi.sh\n"
                + "  st=$(wpa_cli -i wlan0 status 2>/dev/null | sed -n 's/^wpa_state=//p')\n"
                + "  if [ \"$st\" = \"COMPLETED\" ]; then echo CV_WIFI_OK; else echo CV_WIFI_FAIL; fi\n"
                + "  python3 /tmp/cv-depth.py\n"
                + "  ps | grep '[e]go_stereo.py' | awk '{print $1}' | while read p; do kill \"$p\"; done\n"
                + "fi\n"
                + "if [ \"$(head -n 1 /tmp/cv-uvc.txt)\" = \"1\" ]; then\n"
                + "  : > /userdata/camevision-uvc.on\n"
                + "else\n"
                + "  rm -f /userdata/camevision-uvc.on\n"
                + "fi\n"
                + "python3 /tmp/cv-keep-serial.py\n"
                + "echo CV_SETUP_OK\n";
            File.WriteAllText(Path.Combine(dir, "setup.sh"), sh.Replace("\r\n", "\n"));
            File.WriteAllText(Path.Combine(dir, "serial.txt"), serial + "\n");
            File.WriteAllText(Path.Combine(dir, "keep-serial.py"), KeepSerialPy.Replace("\r\n", "\n"));
            string[][] push = {
                new[] { "hostname", "/tmp/cv-hostname" },
                new[] { "time.conf", "/tmp/cv-time.conf" },
                new[] { "wpa.conf", "/tmp/cv-wpa.conf" },
                new[] { "ssh.txt", "/tmp/cv-ssh.txt" },
                new[] { "uvc.txt", "/tmp/cv-uvc.txt" },
                new[] { "depth.txt", "/tmp/cv-depth.txt" },
                new[] { "ssid.txt", "/tmp/cv-ssid.txt" },
                new[] { "depth.py", "/tmp/cv-depth.py" },
                new[] { "serial.txt", "/tmp/cv-serial.txt" },
                new[] { "keep-serial.py", "/tmp/cv-keep-serial.py" },
                new[] { "cv-admin", "/tmp/cv-admin" },
                new[] { "setup.sh", "/tmp/cv-setup.sh" }
            };
            foreach (var pair in push)
            {
                string result = Detector.Run(adb, "-s " + serial + " push \"" + Path.Combine(dir, pair[0]) + "\" " + pair[1]);
                if (result.IndexOf("error", StringComparison.OrdinalIgnoreCase) >= 0 && result.IndexOf("100%") < 0)
                    return "Could not copy settings.";
            }
            string done = Detector.Run(adb, "-s " + serial + " shell sh /tmp/cv-setup.sh", 120000);
            if (sshOn && done.IndexOf("CV_USER_OK") < 0)
                return "The administrator was not saved.";
            if (wifiOn && done.IndexOf("CV_WIFI_OK") < 0)
                return "Wi-Fi did not connect.";
            if (done.IndexOf("CV_SETUP_OK") < 0)
                return "Settings were not saved.";
            if (appOn)
            {
                string phone = Detector.Run(adb, "-s " + serial + " shell sh /userdata/ego_phone_gadget.sh install");
                if (phone.IndexOf("installed", StringComparison.OrdinalIgnoreCase) < 0 && phone.IndexOf("already", StringComparison.OrdinalIgnoreCase) < 0)
                    return "The phone app was not enabled.";
            }
            if (uvcOn)
            {
                var proc = new Process();
                proc.StartInfo.FileName = adb;
                proc.StartInfo.Arguments = "-s " + serial + " shell setsid sh /userdata/camevision-uvc-start.sh";
                proc.StartInfo.UseShellExecute = false;
                proc.StartInfo.CreateNoWindow = true;
                proc.Start();
                proc.WaitForExit(20000);
            }
            return "";
        }

        static string CleanName(string name)
        {
            var sb = new System.Text.StringBuilder();
            foreach (char c in name)
            {
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-')
                    sb.Append(c);
            }
            string text = sb.ToString();
            return text.Length == 0 ? "camevision" : text;
        }

        string DoneText()
        {
            string name = _host.Text.Trim();
            if (name.Length == 0)
                name = "camevision";
            return (_zh ? "主机名 " : "Hostname ") + name + "\n" +
                   (_zh ? "时间 " : "Time ") + _time.Text + "\n" +
                   "SSH " + (_ssh.Checked ? (_zh ? "开" : "on") : (_zh ? "关" : "off")) + "\n" +
                   "Wi-Fi " + (_wifi.Checked ? _ssid.Text.Trim() : (_zh ? "关" : "off")) + "\n" +
                   (_zh ? "深度网络摄像头 " : "Depth webcam ") + (_depth.Checked ? (_zh ? "开" : "on") : (_zh ? "关" : "off")) + "\n" +
                   "UVC " + (_uvc.Checked ? (_zh ? "开" : "on") : (_zh ? "关" : "off")) + "\n" +
                   (_zh ? "手机应用 " : "Phone app ") + (_app.Checked ? (_zh ? "开" : "on") : (_zh ? "关" : "off")) + "\n\n" +
                   (_zh ? "打开页面。" : "Open the page.");
        }

        void SearchWifi()
        {
            _wifiFound.Text = _zh ? "正在搜索…" : "Searching…";
            _wifiNets.Items.Clear();
            string root = _root;
            bool zh = _zh;
            var serials = new List<string>(_seen.AdbSerials);
            var thread = new Thread(() =>
            {
                var found = new List<string>();
                string note = "";
                if (serials.Count == 1)
                {
                    string adb = HostTool(root, "adb.exe");
                    if (adb != null)
                    {
                        string text = Detector.Run(adb, "-s " + serials[0] + " shell iw dev wlan0 scan");
                        found = Strongest(text, true);
                        if (found.Count > 0)
                            note = zh ? "相机：" + found.Count + " 个。点选。" : "Camera: " + found.Count + ". Pick one.";
                    }
                }
                if (found.Count == 0)
                {
                    string text = Detector.Run("netsh", "wlan show networks mode=bssid");
                    found = Strongest(text, false);
                    note = found.Count == 0
                        ? (zh ? "没有网络。可手工输入。" : "None found. Type a name.")
                        : (zh ? "电脑：" + found.Count + " 个。点选。" : "This computer: " + found.Count + ". Pick one.");
                }
                BeginInvoke(new Action(() =>
                {
                    _wifiNets.Items.Clear();
                    foreach (string name in found)
                        _wifiNets.Items.Add(name);
                    _wifiFound.Text = note;
                }));
            });
            thread.IsBackground = true;
            thread.Start();
        }

        static List<string> Strongest(string text, bool fromCamera)
        {
            var best = new Dictionary<string, int>();
            string last = "";
            int signal = fromCamera ? -1000 : 0;
            foreach (string raw in text.Split('\n'))
            {
                string line = raw.Trim();
                if (fromCamera && line.StartsWith("signal:"))
                {
                    string num = line.Substring(7).Trim().Split(' ')[0];
                    double dbm;
                    if (double.TryParse(num, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out dbm))
                        signal = (int)dbm;
                }
                else if (fromCamera && line.StartsWith("SSID:"))
                {
                    Remember(best, line.Substring(5).Trim(), signal);
                    signal = -1000;
                }
                else if (!fromCamera && line.StartsWith("SSID ") && line.IndexOf(':') > 0)
                {
                    last = line.Substring(line.IndexOf(':') + 1).Trim();
                    Remember(best, last, 0);
                }
                else if (!fromCamera && last.Length > 0 && line.StartsWith("Signal"))
                {
                    string digits = "";
                    foreach (char c in line)
                    {
                        if (char.IsDigit(c))
                            digits += c;
                    }
                    int pct;
                    if (int.TryParse(digits, out pct))
                        Remember(best, last, pct);
                }
            }
            var rows = new List<KeyValuePair<string, int>>(best);
            rows.Sort((a, b) => b.Value.CompareTo(a.Value));
            var names = new List<string>();
            foreach (var row in rows)
                names.Add(row.Key);
            return names;
        }

        static void Remember(Dictionary<string, int> best, string name, int signal)
        {
            if (name.Length == 0)
                return;
            int prev;
            if (!best.TryGetValue(name, out prev) || signal > prev)
                best[name] = signal;
        }

        static string AppDir()
        {
            return Path.GetDirectoryName(Application.ExecutablePath) ?? ".";
        }

        static string FindRoot()
        {
            var dir = new DirectoryInfo(AppDir());
            while (dir != null)
            {
                if (File.Exists(Path.Combine(dir.FullName, "host", "adb.exe")))
                    return dir.FullName;
                if (File.Exists(Path.Combine(dir.FullName, "build", "Camevision_EGO_V1.1", "host", "adb.exe")))
                    return dir.FullName;
                dir = dir.Parent;
            }
            return AppDir();
        }

        static string HostTool(string root, string file)
        {
            string[] cands =
            {
                Path.Combine(root, "host", file),
                Path.Combine(root, "build", "Camevision_EGO_V1.1", "host", file)
            };
            foreach (string cand in cands)
            {
                if (File.Exists(cand))
                    return cand;
            }
            return null;
        }

        static Image LoadLogo()
        {
            var dir = new DirectoryInfo(AppDir());
            while (dir != null)
            {
                string path = Path.Combine(dir.FullName, "docs", "assets", "camemake-logo.png");
                if (File.Exists(path))
                {
                    using (var raw = Image.FromFile(path))
                        return new Bitmap(raw);
                }
                dir = dir.Parent;
            }
            return null;
        }
    }

    enum SoftTone { Pink, Ghost }

    sealed class StepButton : Control
    {
        static readonly Color Came = Color.FromArgb(26, 111, 124);
        static readonly Color Ink = Color.FromArgb(34, 34, 34);
        bool _selected;

        public StepButton()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw, true);
            BackColor = Color.White;
            ForeColor = Ink;
        }

        public bool Selected
        {
            get { return _selected; }
            set { _selected = value; Invalidate(); }
        }

        protected override void OnTextChanged(EventArgs e)
        {
            Invalidate();
            base.OnTextChanged(e);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.Clear(BackColor);
            var rect = new Rectangle(0, 0, Width - 1, Height - 1);
            if (_selected)
            {
                using (var fill = new SolidBrush(Came))
                    g.FillPath(fill, RoundPath(rect, 10));
            }
            var color = _selected ? Color.White : Ink;
            using (var font = new Font("Segoe UI", 12f, _selected ? FontStyle.Bold : FontStyle.Regular))
            using (var brush = new SolidBrush(color))
            {
                var format = new StringFormat { LineAlignment = StringAlignment.Center };
                g.DrawString("    " + Text, font, brush, new RectangleF(8, 0, Width - 12, Height), format);
            }
        }

        static GraphicsPath RoundPath(Rectangle rect, int radius)
        {
            int d = radius * 2;
            var path = new GraphicsPath();
            path.AddArc(rect.X, rect.Y, d, d, 180, 90);
            path.AddArc(rect.Right - d, rect.Y, d, d, 270, 90);
            path.AddArc(rect.Right - d, rect.Bottom - d, d, d, 0, 90);
            path.AddArc(rect.X, rect.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            return path;
        }
    }

    sealed class SoftButton : Control
    {
        static readonly Color Pink = Color.FromArgb(232, 75, 138);
        static readonly Color PinkHot = Color.FromArgb(214, 61, 121);
        static readonly Color Came = Color.FromArgb(26, 111, 124);
        static readonly Color Line = Color.FromArgb(228, 221, 212);
        static readonly Color Muted = Color.FromArgb(92, 92, 92);
        static readonly Color Idle = Color.FromArgb(236, 230, 222);
        bool _hot;

        public SoftButton()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw, true);
            BackColor = Color.FromArgb(244, 239, 232);
        }

        public SoftTone Tone { get; set; }

        protected override void OnTextChanged(EventArgs e)
        {
            Invalidate();
            base.OnTextChanged(e);
        }

        protected override void OnMouseEnter(EventArgs e) { _hot = true; Invalidate(); base.OnMouseEnter(e); }
        protected override void OnMouseLeave(EventArgs e) { _hot = false; Invalidate(); base.OnMouseLeave(e); }
        protected override void OnEnabledChanged(EventArgs e) { Invalidate(); base.OnEnabledChanged(e); }

        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.Clear(Parent == null ? BackColor : Parent.BackColor);
            var rect = new Rectangle(0, 0, Width - 1, Height - 1);
            var path = RoundPath(rect, 8);
            Color fill;
            Color text;
            if (!Enabled)
            {
                fill = Idle;
                text = Muted;
            }
            else if (Tone == SoftTone.Ghost)
            {
                fill = Color.White;
                text = Came;
            }
            else
            {
                fill = _hot ? PinkHot : Pink;
                text = Color.White;
            }
            using (var brush = new SolidBrush(fill))
                g.FillPath(brush, path);
            if (Tone == SoftTone.Ghost)
            {
                using (var pen = new Pen(Line))
                    g.DrawPath(pen, path);
            }
            using (var font = new Font("Segoe UI", 11f, FontStyle.Bold))
            using (var brush = new SolidBrush(text))
            {
                var format = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center };
                g.DrawString(Text, font, brush, rect, format);
            }
        }

        static GraphicsPath RoundPath(Rectangle rect, int radius)
        {
            int d = radius * 2;
            var path = new GraphicsPath();
            path.AddArc(rect.X, rect.Y, d, d, 180, 90);
            path.AddArc(rect.Right - d, rect.Y, d, d, 270, 90);
            path.AddArc(rect.Right - d, rect.Bottom - d, d, d, 0, 90);
            path.AddArc(rect.X, rect.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            return path;
        }
    }

    sealed class ChoiceRow : Control
    {
        static readonly Color Came = Color.FromArgb(26, 111, 124);
        static readonly Color Ink = Color.FromArgb(34, 34, 34);
        static readonly Color Muted = Color.FromArgb(92, 92, 92);
        static readonly Color Line = Color.FromArgb(228, 221, 212);
        static readonly Color Wash = Color.FromArgb(232, 243, 244);
        readonly string _title;
        readonly string _detail;

        readonly string _state;
        readonly bool _confirmed;

        public ChoiceRow(string title, string detail, bool picked, string state, bool confirmed)
        {
            _title = title;
            _detail = detail;
            _state = state ?? "";
            _confirmed = confirmed;
            Size = new Size(700, 88);
            Margin = new Padding(0, 0, 0, 12);
            BackColor = picked ? Wash : Color.White;
            Tag = picked;
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw, true);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            bool picked = Tag is bool && (bool)Tag;
            var g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.Clear(Parent == null ? Color.FromArgb(244, 239, 232) : Parent.BackColor);
            var rect = new Rectangle(1, 1, Width - 3, Height - 3);
            var path = RoundPath(rect, 12);
            using (var fill = new SolidBrush(picked ? Wash : Color.White))
                g.FillPath(fill, path);
            using (var pen = new Pen(picked ? Came : Line, picked ? 1.6f : 1f))
                g.DrawPath(pen, path);
            var mark = new Rectangle(18, 22, 44, 44);
            using (var fill = new SolidBrush(Came))
                g.FillPath(fill, RoundPath(mark, 10));
            using (var white = new SolidBrush(Color.White))
            using (var font = new Font("Segoe UI", 11f, FontStyle.Bold))
            {
                var format = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center };
                g.DrawString("CV", font, white, mark, format);
            }
            using (var title = new Font("Segoe UI", 14f, FontStyle.Bold))
            using (var detail = new Font("Segoe UI", 10.5f))
            using (var stateFont = new Font("Segoe UI", 9f, FontStyle.Bold))
            using (var ink = new SolidBrush(Ink))
            using (var muted = new SolidBrush(Muted))
            using (var stateBrush = new SolidBrush(_confirmed ? Came : Color.FromArgb(176, 96, 48)))
            {
                g.DrawString(_title, title, ink, 78, 18);
                g.DrawString(_detail, detail, muted, 78, 46);
                var stateSize = g.MeasureString(_state, stateFont);
                g.DrawString(_state, stateFont, stateBrush, Width - stateSize.Width - 22, 20);
            }
        }

        static GraphicsPath RoundPath(Rectangle rect, int radius)
        {
            int d = radius * 2;
            var path = new GraphicsPath();
            path.AddArc(rect.X, rect.Y, d, d, 180, 90);
            path.AddArc(rect.Right - d, rect.Y, d, d, 270, 90);
            path.AddArc(rect.Right - d, rect.Bottom - d, d, d, 0, 90);
            path.AddArc(rect.X, rect.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            return path;
        }
    }

    sealed class BoardSeen
    {
        public bool HaveAdb;
        public bool HaveTool;
        public bool Maskrom;
        public bool Loader;
        public List<string> AdbSerials = new List<string>();
        public BoardIdentity Identity;
    }

    sealed class BoardIdentity
    {
        public string Product = "";
        public string Configuration = "";
        public string Serial = "";
        public string TestImage = "";
        public List<string> Sensors = new List<string>();
    }

    sealed class CatalogItem
    {
        public string ProductId;
        public string ConfigurationId;
        public string PackageId;
        public string Folder;
        public string Flash;
        public string ProductCode;
        public string NameEn;
        public string NameZh;
        public string ConfigEn;
        public string ConfigZh;
        public bool Beta;
        public string NoteEn;
        public string NoteZh;
        public string Title(bool zh) { return (zh ? NameZh : NameEn) + "  ·  " + (zh ? ConfigZh : ConfigEn); }
        public string Detail(bool zh) { return ""; }
    }

    sealed class Catalog
    {
        readonly List<CatalogItem> _items = new List<CatalogItem>();

        public static Catalog Load(string path)
        {
            var catalog = new Catalog();
            if (!File.Exists(path))
                return catalog;
            var ser = new JavaScriptSerializer();
            var root = ser.Deserialize<Dictionary<string, object>>(File.ReadAllText(path));
            var products = root["products"] as ArrayList;
            if (products == null)
                return catalog;
            foreach (Dictionary<string, object> product in products)
            {
                var configs = product["configurations"] as ArrayList;
                if (configs == null)
                    continue;
                foreach (Dictionary<string, object> config in configs)
                {
                    catalog._items.Add(new CatalogItem
                    {
                        ProductId = Str(product, "id"),
                        ConfigurationId = Str(config, "id"),
                        PackageId = Str(config, "package"),
                        Folder = Str(config, "folder"),
                        Flash = Str(config, "flash"),
                        ProductCode = Str(config, "product_code"),
                        NameEn = Str(product, "name_en"),
                        NameZh = Str(product, "name_zh"),
                        ConfigEn = Str(config, "name_en"),
                        ConfigZh = Str(config, "name_zh"),
                        Beta = Flag(config, "beta"),
                        NoteEn = Str(config, "note_en"),
                        NoteZh = Str(config, "note_zh")
                    });
                }
            }
            return catalog;
        }

        public List<CatalogItem> All()
        {
            return _items;
        }

        public CatalogItem Find(string product, string configuration)
        {
            foreach (var item in _items)
            {
                if (item.ProductId == product && item.ConfigurationId == configuration)
                    return item;
            }
            return null;
        }

        static string Str(Dictionary<string, object> row, string key)
        {
            object value;
            return row.TryGetValue(key, out value) && value != null ? value.ToString() : "";
        }

        static bool Flag(Dictionary<string, object> row, string key)
        {
            object value;
            if (!row.TryGetValue(key, out value) || value == null)
                return false;
            if (value is bool)
                return (bool)value;
            string text = value.ToString();
            return text == "true" || text == "True";
        }
    }

    static class Detector
    {
        public static BoardSeen Look(string root)
        {
            var seen = new BoardSeen();
            string adb = HostTool(root, "adb.exe");
            string tool = HostTool(root, "upgrade_tool.exe");
            seen.HaveAdb = adb != null;
            seen.HaveTool = tool != null;
            if (adb != null)
                seen.AdbSerials = AdbSerials(adb);
            if (tool != null)
            {
                string ld = Run(tool, "ld");
                seen.Maskrom = ld.IndexOf("Maskrom", StringComparison.OrdinalIgnoreCase) >= 0;
                seen.Loader = ld.IndexOf("Loader", StringComparison.OrdinalIgnoreCase) >= 0;
            }
            if (seen.AdbSerials.Count == 1 && adb != null)
                seen.Identity = ReadIdentity(adb, seen.AdbSerials[0]);
            return seen;
        }

        static List<string> AdbSerials(string adb)
        {
            var list = new List<string>();
            foreach (string raw in Run(adb, "devices").Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries))
            {
                string[] parts = raw.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length >= 2 && parts[1] == "device")
                    list.Add(parts[0]);
            }
            return list;
        }

        static BoardIdentity ReadIdentity(string adb, string serial)
        {
            string text = Run(adb, "-s " + serial + " shell cat /userdata/camevision/board.json");
            int start = text.IndexOf('{');
            int end = text.LastIndexOf('}');
            if (start < 0 || end <= start)
                return null;
            try
            {
                var ser = new JavaScriptSerializer();
                var row = ser.Deserialize<Dictionary<string, object>>(text.Substring(start, end - start + 1));
                var id = new BoardIdentity
                {
                    Product = Str(row, "product"),
                    Configuration = Str(row, "configuration"),
                    Serial = Str(row, "serial"),
                    TestImage = Str(row, "test_image")
                };
                var sensors = row.ContainsKey("sensors") ? row["sensors"] as ArrayList : null;
                if (sensors != null)
                {
                    foreach (Dictionary<string, object> sensor in sensors)
                        id.Sensors.Add(Str(sensor, "model"));
                }
                if (id.Product.Length == 0 || id.Configuration.Length == 0)
                    return null;
                return id;
            }
            catch (Exception)
            {
                return null;
            }
        }

        static string Str(Dictionary<string, object> row, string key)
        {
            object value;
            return row.TryGetValue(key, out value) && value != null ? value.ToString() : "";
        }

        static string HostTool(string root, string file)
        {
            string[] cands =
            {
                Path.Combine(root, "host", file),
                Path.Combine(root, "build", "Camevision_EGO_V1.1", "host", file)
            };
            foreach (string cand in cands)
            {
                if (File.Exists(cand))
                    return cand;
            }
            return null;
        }

        public static string Run(string file, string args)
        {
            return Run(file, args, 20000);
        }

        public static string Run(string file, string args, int timeoutMs)
        {
            try
            {
                var proc = new Process();
                proc.StartInfo.FileName = file;
                proc.StartInfo.Arguments = args;
                proc.StartInfo.UseShellExecute = false;
                proc.StartInfo.RedirectStandardOutput = true;
                proc.StartInfo.RedirectStandardError = true;
                proc.StartInfo.CreateNoWindow = true;
                proc.Start();
                string stderr = "";
                var errThread = new Thread(() => stderr = proc.StandardError.ReadToEnd());
                errThread.IsBackground = true;
                errThread.Start();
                string stdout = proc.StandardOutput.ReadToEnd();
                if (!proc.WaitForExit(timeoutMs))
                {
                    try { proc.Kill(); } catch (Exception) { }
                    errThread.Join(1000);
                    return stdout + stderr;
                }
                errThread.Join(1000);
                return stdout + stderr;
            }
            catch (Exception)
            {
                return "";
            }
        }
    }

    sealed class ChangesForm : Form
    {
        static readonly Color Came = Color.FromArgb(26, 111, 124);
        static readonly Color Ink = Color.FromArgb(34, 34, 34);
        static readonly Color Paper = Color.FromArgb(244, 239, 232);

        public ChangesForm(bool zh)
        {
            Text = zh ? "更新" : "Changes";
            StartPosition = FormStartPosition.CenterParent;
            ClientSize = new Size(560, 640);
            BackColor = Paper;
            Font = new Font("Segoe UI", 11f);
            var title = new Label
            {
                Text = "1.3.2",
                Font = new Font("Segoe UI", 22f, FontStyle.Bold),
                ForeColor = Came,
                BackColor = Paper,
                AutoSize = true,
                Location = new Point(28, 22)
            };
            var scroll = new Panel
            {
                Location = new Point(0, 72),
                Size = new Size(560, 568),
                AutoScroll = true,
                BackColor = Paper
            };
            string file = zh ? "changes-zh.txt" : "changes.txt";
            string path = Path.Combine(Path.GetDirectoryName(Application.ExecutablePath) ?? ".", file);
            string body = File.Exists(path) ? File.ReadAllText(path) : "";
            scroll.Controls.Add(new Label
            {
                Text = body.Trim(),
                Font = new Font("Segoe UI", 12f),
                ForeColor = Ink,
                BackColor = Paper,
                AutoSize = true,
                MaximumSize = new Size(500, 0),
                Location = new Point(28, 0)
            });
            Controls.Add(title);
            Controls.Add(scroll);
        }
    }

    sealed class WikiForm : Form
    {
        static readonly Color Came = Color.FromArgb(26, 111, 124);
        static readonly Color Ink = Color.FromArgb(34, 34, 34);
        static readonly Color Muted = Color.FromArgb(92, 92, 92);
        static readonly Color Line = Color.FromArgb(228, 221, 212);
        static readonly Color Paper = Color.FromArgb(244, 239, 232);
        readonly WebView2 _view;
        readonly Label _status;

        public WikiForm(bool zh)
        {
            Text = zh ? "CameVision 1.1.0 资料" : "CameVision 1.1.0 documentation";
            StartPosition = FormStartPosition.CenterParent;
            ClientSize = new Size(1180, 820);
            BackColor = Paper;
            Font = new Font("Segoe UI", 10f);
            var header = new Panel { Dock = DockStyle.Top, Height = 64, BackColor = Color.White };
            header.Paint += (s, e) =>
            {
                using (var pen = new Pen(Line))
                    e.Graphics.DrawLine(pen, 0, header.Height - 1, header.Width, header.Height - 1);
            };
            var logo = LoadLogo();
            if (logo != null)
            {
                header.Controls.Add(new PictureBox
                {
                    Image = logo,
                    SizeMode = PictureBoxSizeMode.Zoom,
                    Location = new Point(20, 14),
                    Size = new Size(168, 34),
                    BackColor = Color.White
                });
            }
            header.Controls.Add(new Label
            {
                Text = zh ? "资料  1.1.0" : "Documentation  1.1.0",
                Font = new Font("Segoe UI", 14f, FontStyle.Bold),
                ForeColor = Ink,
                BackColor = Color.White,
                AutoSize = true,
                Location = new Point(204, 10)
            });
            header.Controls.Add(new Label
            {
                Text = zh ? "公开资料在这个工具里。原理图不在其中。" : "The open pages for this version are in this tool. Schematics are not included.",
                Font = new Font("Segoe UI", 10f),
                ForeColor = Muted,
                BackColor = Color.White,
                AutoSize = true,
                Location = new Point(206, 34)
            });
            _status = new Label
            {
                Text = zh ? "正在打开…" : "Opening…",
                ForeColor = Came,
                BackColor = Paper,
                Dock = DockStyle.Fill,
                TextAlign = ContentAlignment.MiddleCenter,
                Font = new Font("Segoe UI", 12f)
            };
            _view = new WebView2 { Dock = DockStyle.Fill, Visible = false };
            Controls.Add(_view);
            Controls.Add(_status);
            Controls.Add(header);
            Load += (s, e) => OpenWiki(zh);
        }

        static Image LoadLogo()
        {
            var dir = new DirectoryInfo(Path.GetDirectoryName(Application.ExecutablePath) ?? ".");
            while (dir != null)
            {
                string path = Path.Combine(dir.FullName, "docs", "assets", "camemake-logo.png");
                if (File.Exists(path))
                {
                    using (var raw = Image.FromFile(path))
                        return new Bitmap(raw);
                }
                string packed = Path.Combine(dir.FullName, "wiki", "1.1.0", "assets", "camemake-logo.png");
                if (File.Exists(packed))
                {
                    using (var raw = Image.FromFile(packed))
                        return new Bitmap(raw);
                }
                dir = dir.Parent;
            }
            return null;
        }

        void OpenWiki(bool zh)
        {
            string root = Path.Combine(Path.GetDirectoryName(Application.ExecutablePath) ?? ".", "wiki", "1.1.0");
            string rel = zh ? Path.Combine("zh", "index.html") : "index.html";
            string path = Path.Combine(root, rel);
            if (!File.Exists(path))
                path = Path.Combine(root, "index.html");
            if (!File.Exists(path))
            {
                _status.Text = path;
                return;
            }
            string data = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "Camemake", "CameVisionFlash", "webview");
            try
            {
                Directory.CreateDirectory(data);
            }
            catch (Exception)
            {
            }
            var uri = new Uri(path);
            CoreWebView2Environment.CreateAsync(null, data).ContinueWith(envTask =>
            {
                if (envTask.IsFaulted || envTask.IsCanceled)
                {
                    BeginInvoke(new Action(() => _status.Text = envTask.Exception == null ? "Stopped" : envTask.Exception.GetBaseException().Message));
                    return;
                }
                BeginInvoke(new Action(() =>
                {
                    _view.EnsureCoreWebView2Async(envTask.Result).ContinueWith(ready =>
                    {
                        BeginInvoke(new Action(() =>
                        {
                            if (ready.IsFaulted || ready.IsCanceled)
                            {
                                _status.Text = ready.Exception == null ? "Stopped" : ready.Exception.GetBaseException().Message;
                                return;
                            }
                            _status.Visible = false;
                            _view.Visible = true;
                            _view.Source = uri;
                        }));
                    });
                }));
            });
        }
    }
}
