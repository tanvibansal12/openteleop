// One Euro filter (Casiez, Roussel, Vogel, CHI 2012): adaptive low-pass whose cutoff rises
// with speed, trading jitter at rest against lag during fast motion.
//   minCutoff [Hz]: jitter at rest (lower = smoother, laggier)
//   beta: speed coefficient (higher = less lag when moving fast)
export class OneEuroFilter {
  private x: number | null = null
  private dx = 0
  private t: number | null = null
  private readonly minCutoff: number
  private readonly beta: number
  private readonly dCutoff: number

  constructor(minCutoff = 1.0, beta = 0.0, dCutoff = 1.0) {
    this.minCutoff = minCutoff
    this.beta = beta
    this.dCutoff = dCutoff
  }

  private static alpha(cutoff: number, dt: number): number {
    const tau = 1 / (2 * Math.PI * cutoff)
    return 1 / (1 + tau / dt)
  }

  /** `t` in seconds, strictly increasing. */
  filter(value: number, t: number): number {
    if (this.x === null || this.t === null || t <= this.t) {
      this.x = value
      this.dx = 0
      this.t = t
      return value
    }
    const dt = t - this.t
    this.t = t
    const dxRaw = (value - this.x) / dt
    this.dx += OneEuroFilter.alpha(this.dCutoff, dt) * (dxRaw - this.dx)
    const cutoff = this.minCutoff + this.beta * Math.abs(this.dx)
    this.x += OneEuroFilter.alpha(cutoff, dt) * (value - this.x)
    return this.x
  }

  reset(): void {
    this.x = null
    this.t = null
    this.dx = 0
  }
}
