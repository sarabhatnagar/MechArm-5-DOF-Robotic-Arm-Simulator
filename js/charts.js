/**
 * charts.js — Live Multi-Mode Telemetry Graph (Angles, XYZ Position, Joint Velocities) & CSV Export
 */
export class TelemetryManager {
  constructor(canvasEl) {
    this.mode = 'angles'; // 'angles' | 'position' | 'velocity'
    this.maxSamples = 160;
    this.records = []; // Full session history for CSV export

    this.chart = new Chart(canvasEl.getContext('2d'), {
      type: 'line',
      data: { labels: [], datasets: [] },
      options: {
        responsive: true,
        maintainAspectRatio: false,
        animation: false,
        interaction: { mode: 'index', intersect: false },
        plugins: {
          legend: { labels: { color: '#cbd5e1', font: { size: 10, family: 'monospace' }, boxWidth: 12 } }
        },
        scales: {
          x: { ticks: { color: '#64748b', maxTicksLimit: 10, font: { size: 9 } }, grid: { color: '#1e2530' } },
          y: { ticks: { color: '#94a3b8', font: { size: 9 } }, grid: { color: '#1e2530' } }
        }
      }
    });

    this.setMode('angles');
  }

  setMode(mode) {
    this.mode = mode;
    const palette = ['#00b8d9', '#3b82f6', '#22c55e', '#f59e0b', '#ec4899'];
    if (mode === 'angles') {
      this.chart.data.datasets = ['J1 (°)', 'J2 (°)', 'J3 (°)', 'J4 (°)', 'J5 (°)'].map((lbl, i) => ({
        label: lbl, data: [], borderColor: palette[i], borderWidth: 1.6, pointRadius: 0, tension: 0.15
      }));
    } else if (mode === 'position') {
      this.chart.data.datasets = ['TCP X (mm)', 'TCP Y (mm)', 'TCP Z (mm)'].map((lbl, i) => ({
        label: lbl, data: [], borderColor: ['#ef4444', '#22c55e', '#3b82f6'][i], borderWidth: 1.8, pointRadius: 0, tension: 0.15
      }));
    } else {
      this.chart.data.datasets = ['ω1 (°/s)', 'ω2 (°/s)', 'ω3 (°/s)', 'ω4 (°/s)', 'ω5 (°/s)'].map((lbl, i) => ({
        label: lbl, data: [], borderColor: palette[i], borderWidth: 1.6, pointRadius: 0, tension: 0.15
      }));
    }
    this._rebuildWindow();
  }

  recordSample(timeSec, angles, tcp, velocities) {
    const row = { timeSec, angles: [...angles], tcp: { ...tcp }, velocities: [...velocities] };
    this.records.push(row);
    this._pushToChart(row);
  }

  _pushToChart(row) {
    const lbl = row.timeSec.toFixed(1) + 's';
    this.chart.data.labels.push(lbl);
    if (this.chart.data.labels.length > this.maxSamples) this.chart.data.labels.shift();

    const vals =
      this.mode === 'angles' ? row.angles :
      this.mode === 'position' ? [row.tcp.x, row.tcp.y, row.tcp.z] :
      row.velocities;

    this.chart.data.datasets.forEach((ds, i) => {
      ds.data.push(Number(vals[i].toFixed(2)));
      if (ds.data.length > this.maxSamples) ds.data.shift();
    });
    this.chart.update('none');
  }

  _rebuildWindow() {
    this.chart.data.labels = [];
    this.chart.data.datasets.forEach(ds => { ds.data = []; });
    const recent = this.records.slice(-this.maxSamples);
    recent.forEach(r => this._pushToChart(r));
    this.chart.update('none');
  }

  clear() {
    this.records = [];
    this._rebuildWindow();
  }

  exportCSV() {
    const header = 'time_s,j1_deg,j2_deg,j3_deg,j4_deg,j5_deg,tcp_x_mm,tcp_y_mm,tcp_z_mm,w1_deg_s,w2_deg_s,w3_deg_s,w4_deg_s,w5_deg_s\n';
    const body = this.records.map(r => [
      r.timeSec.toFixed(3),
      ...r.angles.map(v => v.toFixed(3)),
      r.tcp.x.toFixed(3), r.tcp.y.toFixed(3), r.tcp.z.toFixed(3),
      ...r.velocities.map(v => v.toFixed(3))
    ].join(',')).join('\n');

    const blob = new Blob([header + body], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `mecharm_telemetry_${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(url);
  }
}