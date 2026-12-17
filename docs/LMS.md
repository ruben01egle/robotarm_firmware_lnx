# Learning and compensating motor torque ripple

An online learner, run once per sample in the real-time loop. It estimates the torque ripple bound to the rotor angle, including how the ripple changes with load, and feeds it forward as compensation.

## Notation

| symbol | meaning |
|---|---|
| $j$ | sample index (one RT cycle) |
| $T_s$, $f_s$ | sample time, rate (2 ms, 500 Hz) |
| $q_{r,j}$ | measured rotor angle (motor side, mechanical) |
| $\dot q_{r,j}$ | rotor speed, differentiated from the unwrapped $q_r$ |
| $\dot q_{\text{ref},j}$, $\ddot q_{\text{ref},j}$ | reference rotor speed and acceleration, signed gear ratio times the output reference (the sign follows encoder0) |
| $\tau_{\text{drive},j}$ | torque reported by the drive (from current) |
| $\tau_j$ | load: low-passed $\tau_{\text{drive}}$ (scheduling signal, section 2) |
| $\tau_{\lim}$ | actuator effort limit |
| $y_j$ | torque ripple as seen by the drive (target, defined below) |
| $\hat y_j$ | predicted ripple compensation torque |
| $g_b$, $b = 1,\dots,n_b$ | angle basis functions (harmonics) |
| $\varphi^{(i)}$, $i = 1,\dots,n_p$ | load basis functions (hats) |
| $\Theta_b^{(i)}$ | weight of the pair $(i, b)$ |
| $\theta$ | stacked weight vector |
| $\tilde U_j$ | regressor |
| $e_j$ | prediction error |
| $w_j$ | step size (scalar output weighting) |
| $\Gamma_j$ | learning gate (diagonal, per parameter) |
| $b_j$, $T_b$ | bias (slow part of the error) and its time constant |

## 1. Model: ripple over rotor angle

The ripple is periodic in the rotor angle and contains only a few orders $r$ per mechanical rotor revolution (20, 36, 40 on the LA8308; 14, 24, 28 on the wrist). The map $q_r \mapsto y$ is non-linear, so $q_r$ is a scheduling signal, not an input. For each order we use one sin and one cos:

$$g_1 = \sin(r_1 q_r),\quad g_2 = \cos(r_1 q_r),\quad g_3 = \sin(r_2 q_r),\ \dots \qquad n_b = 2\,n_{\text{orders}}$$

$$\hat y_j = \sum_{b=1}^{n_b} g_b(q_{r,j})\,\Theta_b$$

## 2. Adding the load dependency

The amplitude and phase of each order change with load, so each weight becomes a function of load: $\Theta_b \to \Theta_b(\tau)$. To keep the model linear in the learned parameters, $\Theta_b(\tau)$ is expanded with a second set of basis functions:

$$\Theta_b(\tau) = \sum_{i=1}^{n_p} \varphi^{(i)}(\tau)\,\Theta_b^{(i)}$$

Substituting this gives

$$\hat y_j = \sum_{i=1}^{n_p}\sum_{b=1}^{n_b} \underbrace{\varphi^{(i)}(\tau_j)\,g_b(q_{r,j})}_{\text{regressor } \tilde U_j}\;\underbrace{\Theta_b^{(i)}}_{\text{weights } \theta}$$

### Choice of $\varphi^{(i)}$: hat functions

The hats sit on a grid of loads $\tau^{(1)} < \dots < \tau^{(n_p)}$. At any load only two neighbouring hats are non-zero, with values $h$ and $1-h$, so $\Theta_b(\tau)$ is a linear interpolation between grid values. There are two reasons for using hats:

- **Fewest assumptions.** The relation between load and ripple is unknown. The only assumption is that it is continuous and roughly linear between grid points. The downside is more parameters.
- **Locality.** The robot operates at one load for long blocks of time. An update at one load changes only the two hats around it, so what was learned at other loads stays intact. A global basis in load (e.g. $\Theta_b^{(0)} + \Theta_b^{(1)}\tau$), or a shared base term plus a table, couples all loads. With block-wise data such a model keeps undoing itself. A shared base plus hats is additionally non-identifiable, because the hats sum to one.

The outer hats are held at one beyond the grid, so loads outside the grid use the nearest learned values instead of zero.

### Grid

$n_p + 2$ points spaced with sinh over $\pm\tau_{\lim}$, the two outer ones dropped:

$$\tau^{(i)} = \tau_{\lim}\,\frac{\sinh(3 u_i)}{\sinh 3}, \qquad u_i = -1 + \frac{2i}{n_p + 1},\quad i = 1,\dots,n_p$$

With $n_p = 15$ the grid is dense around zero and the last point sits at about 69% of $\tau_{\lim}$. The ends would hardly ever be visited, so they would never learn properly; the held outer hat covers that range instead. Grid points that are never visited stay at zero.

### Load signal $\tau_j$

The load is the drive torque, low-passed with a 2nd-order filter at 0.5 Hz:

$$\tau_j = \mathrm{LP}_{0.5\,\text{Hz}}\big(\tau_{\text{drive}}\big)_j$$

The measured torque contains everything the motor really carries (gravity, payload, contact) in every control mode. It also contains the ripple, feedback torque from tracking errors, stick-slip and current noise. Unfiltered, these make the hat position jump around, mostly where the grid is dense, around zero load. The updates then smear over neighbouring grid points. The load changes slowly and the ripple is only learned at $\ge 1$ Hz, so the filter separates the two. Its lag doesn't matter, because the ripple changes smoothly with load. In the offline replay the raw torque lost up to 0.10 of the score (axis 1) and 0.5 Hz was best overall.

## 3. Linear regression

Stack the weights with $i$ outer and $b$ inner:

$$\theta = \big[\Theta_1^{(1)}, \dots, \Theta_{n_b}^{(1)},\ \Theta_1^{(2)}, \dots, \Theta_{n_b}^{(n_p)}\big]^\top \in \mathbb R^{n_p n_b}$$

$$\tilde U_j = \big[\varphi^{(i)}(\tau_j)\,g_b(q_{r,j})\big]_{i,b} \in \mathbb R^{1\times n_p n_b}$$

$$\hat y_j = \tilde U_j\,\theta_j$$

At each sample only the $2 n_b$ entries belonging to the two active hats are non-zero.

## 4. Error, cost and update law

**Error:**

$$e_j = y_j - \hat y_j - b_j = y_j - \tilde U_j\,\theta_j - b_j$$

$\tilde U_j$ is always evaluated at the measured angle $q_{r,j}$: that is the angle the reported torque belongs to. $b_j$ is the bias, a scalar that takes the slow, non-periodic part of the error (see Bias below).

**Update law:**

$$\theta_{j+1} = \theta_j + L_j\,e_j$$

**Choice of $L_j$: gradient step (G-IML).** There is one output, so the output weighting is a scalar $w_j$ and the cost is

$$f(\theta) = \tfrac12\,w_j\,\big(y_j - \tilde U_j\theta\big)^2, \qquad \nabla f = -\tilde U_j^\top w_j\,e_j$$

The update takes one step along the negative gradient, restricted by the gate $\Gamma_j$ to the parameters that are being learned (section 5). It does not solve for the minimum. Hence

$$L_j = \Gamma_j\,\tilde U_j^\top w_j \qquad\Rightarrow\qquad \theta_{j+1} = \theta_j + \Gamma_j\,\tilde U_j^\top w_j\,\big(y_j - \tilde U_j\,\theta_j\big)$$

With several outputs, $w_j$ would become a matrix that weighs them against each other (different units and noise). With one output there is nothing to balance: $w_j$ is only the step size.

### Bias

The error contains more than the ripple: gravity model errors, friction errors, payload. They are slow and not periodic in the rotor angle. Over whole periods they cancel in the update, because $\sum \cos(r q_r) = 0$. Within a period they make $\theta$ walk away and back, and at partial periods they leave a net error in $\theta$. That happens at every reversal and speed change, and every time the gate opens or closes. A gravity error of 0.5 Nm is ten times a 50 mNm ripple.

A scalar $b$ takes the slow part. Formally it is one more parameter with the constant regressor 1, not scheduled over the hats and not gated per order:

$$\bar\theta = \begin{bmatrix}\theta \\ b\end{bmatrix}, \qquad \bar U_j = \begin{bmatrix}\tilde U_j & 1\end{bmatrix}, \qquad e_j = y_j - \bar U_j\,\bar\theta_j$$

The update stays the gradient step, with a diagonal step size that gives $b$ its own weight $w_b$:

$$\bar\theta_{j+1} = \bar\theta_j + \operatorname{diag}\big(w_j\Gamma_j,\ w_b\big)\,\bar U_j^\top e_j, \qquad w_b = \frac{T_s}{T_b}$$

For $b$ alone that is

$$b_{j+1} = b_j + \frac{T_s}{T_b}\,e_j, \qquad T_b = 0.5\ \text{s}$$

In code it is one line after the loops over hats and orders.

The step of $b$ is larger than that of $\theta$, not smaller: $w_b = 0.002/0.5 = 4\cdot 10^{-3}$ against $w_j \approx 5\cdot 10^{-4}$. Its regressor is a constant 1, while the one of $\theta$ ($h \cdot \sin/\cos$) has an average power of about $\tfrac14$. So $b$ settles about 60 times faster, with $T_b = 0.5$ s against $T_c = 30$ s. That is the point: $b$ has to take the slow error before it reaches $\theta$.

$w_b$ is not part of the normalization of $w_j$. Including the 1 in the denominator would couple the two step sizes. Stability is not affected: per sample the error shrinks by $1 - w_j\,\tilde U_j\Gamma_j\tilde U_j^\top - w_b$, and both terms are far below 1.

This is a first-order low pass of the residual with its corner at $1/(2\pi T_b) \approx 0.3$ Hz. Everything slow ends up in $b$, everything at the ripple frequencies in $\theta$. That is why $f_{\min} = 1$ Hz sits clearly above the corner: closer to it, $b$ would chase a slow ripple and eat it.

- $b$ is only used in the error. It is never applied as compensation, since friction and gravity errors belong in their own models.
- It is updated while the actuator may learn and at least one order is open, like $\theta$.
- It is not persisted; it starts at 0.
- A persistently large $b$ means the friction or dynamics model is off. It can be published as a diagnostic.

In the offline replay, removing the bias cost 0.08–0.16 of the score on axis 1, axis 2 and the wrist; axes 3 and 4 were unaffected. It does not replace the acceleration gate: ramps of a few hundred ms are too short for $T_b$.

### Sparse form

$\tilde U_j$ is never built. All hats are zero except $\varphi^{(g)} = h$ and $\varphi^{(g+1)} = 1 - h$, so the prediction collapses to interpolating the two neighbouring grid points and evaluating at the angle:

$$\tilde U_j\theta_j = \sum_b g_b\,\big(h\,\Theta_b^{(g)} + (1-h)\,\Theta_b^{(g+1)}\big)$$

$\Gamma_j$ and $w_j$ are diagonal and scalar, so each weight gets its own update, $\Theta_b^{(i)} \mathrel{+}= w_j\,\Gamma_b\,e_j\,\varphi^{(i)}\,g_b$. It is zero for every inactive hat ($\varphi^{(i)} = 0$) and every closed order ($\Gamma_b = 0$). What remains is

$$\Theta_b^{(g)} \mathrel{+}= w_j\,e_j\,h\,g_b, \qquad \Theta_b^{(g+1)} \mathrel{+}= w_j\,e_j\,(1-h)\,g_b \qquad \text{for the open } b$$

That is at most $2 n_b = 12$ weights per sample instead of $n_p n_b = 90$. With $\theta$ stored hat-outer, the weights of grid point $i$ and order $k$ are at index $i\,n_b + 2k$ (sin) and $i\,n_b + 2k + 1$ (cos).

- The prediction uses all orders, the update only the open ones: $e_j$ is the residual of the whole model.
- Compute $e_j$ completely before updating; otherwise weights already changed in this sample enter the error.
- Clamp $g$ to $[0, n_p - 2]$. Beyond the grid, $h$ is then 1 or 0 and one of the two updates is zero, so the held outer hat needs no special case.

## 5. Step size $w_j$ and gate $\Gamma_j$

**Gate $\Gamma_j$.** $\Gamma_j$ is diagonal, with one entry per parameter: 1 if the parameter's order $r$ is currently being learned, 0 otherwise. All orders are closed unless the actuator may learn at all:

- position mode, so the drive's feedback supplies the ripple (in torque mode there is no drive feedback to learn from),
- learning enabled,
- nothing is saturated (neither the drive command nor the compensation clamp),
- about constant speed: $|\ddot q_{\text{ref},j}| \le 0.5\,|\dot q_{\text{ref},j}|$ (no start/stop transients).

If so, order $r$ is learned while its ripple frequency, from the reference speed, lies in the learning band:

$$f_{\min} \le \frac{r\,|\dot q_{\text{ref},j}|}{2\pi} \le f_{\max}$$

The reference speed is used because the measured one contains the ripple itself.

- Below the band, the error is dominated by model and friction errors and stick-slip. $f_{\min} = 1$ Hz.
- Above the band, the drive loop can no longer follow, so its feedback torque stops matching the ripple (the phase of $P$ in section 6 passes 90°). $f_{\max}$ is per actuator: 3 Hz (axis 1, it diverged at 4 Hz), 4 Hz (axis 2), 10 Hz (axes 3, 4 and wrist).

Gating is used instead of band-pass filtering the error. A filter would shift the phase of $e_j$ relative to $\tilde U_j$ and could make learning diverge. The harmonic regressor already selects only the component at $r\,\dot q_r$: friction and model errors at other frequencies average out over whole revolutions. The bias (section 4) takes their slow part, so partial revolutions don't leave it in $\theta$.

**Step size $w_j$ (normalized).** The update keeps the model error non-increasing as long as $0 < w_j < 2 / (\tilde U_j\Gamma_j\tilde U_j^\top)$. The step is therefore normalized with the energy of the active part of the regressor:

$$w_j = \frac{\mu}{\epsilon + \tilde U_j\,\Gamma_j\,\tilde U_j^\top}, \qquad 0 < \mu < 2,\ \ \epsilon > 0 \text{ small}$$

Since $\sin^2 + \cos^2 = 1$ for each order and the two active hats are $h$ and $1-h$, the denominator has a closed form:

$$\tilde U_j\,\Gamma_j\,\tilde U_j^\top = n_{\text{active},j}\,\big(h^2 + (1-h)^2\big) \;\in\; \big[\tfrac12\,n_{\text{active},j},\ n_{\text{active},j}\big]$$

Here $n_{\text{active},j}$ is the number of orders whose gate is open at sample $j$. $\mu$ trades tracking speed against noise. For each order, the learner acts like an adaptive notch at $r\,\dot q_r$ whose bandwidth grows with $\mu$.

**$\mu$ from a time constant.** $\mu$ is per sample, so it depends on $f_s$. Configure a time constant $T_c$ in learning (gated) time instead, and compute $\mu$ once at configure:

$$\mu = \frac{16\,n_{\text{orders}}}{3\,T_c\,f_s}$$

$T_c$ is the time scale of the offline replay, which used the unnormalized step $8/(T_c f_s)$ per weight. The formula gives the same step on average, with all orders open and the average $h^2 + (1-h)^2 = 2/3$. With $T_c = 30$ s, 3 orders and 500 Hz: $\mu \approx 1.1\cdot 10^{-3}$. $T_c = 30$ s was validated in the replay; $\mu = 0.01$ would be $T_c \approx 3$ s.

$T_c$ is not the settling time itself. The normalization makes the prediction at the visited load converge at the same rate for every $h$: per open order, its error decays by $\mu / (2 n_{\text{open}})$ per sample. That is a time constant of

$$T_{\text{local}} = \frac{2\,n_{\text{open}}}{\mu f_s} = \frac{3\,T_c}{8}\,\frac{n_{\text{open}}}{n_{\text{orders}}}$$

about 11 s with all orders open, and about 4 s with one of three open. In between grid points each weight only gets its share $h$ or $1-h$ of the step, so learning the grid point values themselves, and with them the whole table over several loads, takes longer.

## 6. Plan: target signal and compensation

**Target.** The learner uses the torque the drive reports and the feedforward torque that was sent for that sample:

$$y_j = \tau_{\text{drive},j} - \tau_{\text{ff,base},j} = \tau_{\text{drive},j} - \tau_{\text{ff,sent},j} + \hat y_{\text{sent},j}$$

$\tau_{\text{ff,base}}$ is the feedforward without ripple compensation (controller plus friction compensation). Take $\tau_{\text{ff,sent}}$ and $\hat y_{\text{sent}}$ from the frame that matches the reported sample, so the compensation is subtracted exactly once.

**Compensation.** $\hat y$ is added to the feedforward:

$$\tau_{\text{ff},j} = \tau_{\text{ff,base},j} + \hat y_{\text{sent},j}$$

**Error = feedback torque.** Combining the two:

$$e_j = y_j - \tilde U_j\,\theta_j - b_j \approx \tau_{\text{drive},j} - \tau_{\text{ff,sent},j} - b_j \approx \tau_{\text{fb},j} - b_j$$

The order is reported minus sent; the other way round flips the sign and diverges. The learner takes over what the drive's feedback repeatedly supplies at a given rotor angle (feedback-error learning). $\hat y$ converges to the compensation torque, i.e. minus the ripple, and the sign follows automatically.

The two forms of $e_j$ are equal only if the sent compensation equals $\tilde U_j\theta_j$. It doesn't exactly: it was computed earlier, at the predicted angle, and may be clamped or faded. Use $e_j = y_j - \tilde U_j\theta_j - b_j$, with $\tilde U_j$ at the measured angle.

**Why a soft drive PID is fine.** For each order, the remaining ripple evolves as $\delta \leftarrow (1 - \mu P)\,\delta$, where $P(j\omega) = C/(-J\omega^2 + C)$ is the drive loop's complementary sensitivity ($C$ = PID, $J$ = rotor inertia). The fixed point is full compensation for any $|P|$. A soft PID only slows learning. Convergence requires $|\angle P(j r\dot q_r)| < 90°$, which holds up to about the closed-loop peak.

**Delay.** The applied compensation is evaluated at the predicted angle $q_{r,j} + \dot q_{r,j}\,T_d$, where $T_d$ is the delay from command to torque. Learning always uses the measured angle.

**Fading at high speed.** The compensation is applied in every mode and also outside the learning band, but faded out per order at high ripple frequencies, $f_r = r\,|\dot q_{r,j}|/2\pi$:

$$\alpha_r = \begin{cases} 1 & f_r \le f_{\text{fade,start}} \\ \dfrac{f_{\text{fade,end}} - f_r}{f_{\text{fade,end}} - f_{\text{fade,start}}} & f_{\text{fade,start}} < f_r < f_{\text{fade,end}} \\ 0 & f_r \ge f_{\text{fade,end}} \end{cases}$$

Up there the 500 Hz command is a staircase (the drive holds the feedforward until the next frame), errors in $\dot q_r$ and $T_d$ become large phase errors, and close to $f_s/2$ the output only aliases. The rotor inertia filters ripple at those frequencies anyway. The fade is independent of the learning band: $f_{\min} < f_{\max} \le f_{\text{fade,start}} < f_{\text{fade,end}} < f_s/2$. Between $f_{\max}$ and $f_{\text{fade,start}}$ the compensation is applied but not learned.

**Clamp.** The applied compensation is limited to 5% of the actuator effort limit, separately from the friction compensation (10%):

$$\hat y_{\text{sent},j} = \operatorname{clamp}\Big(\sum_r \alpha_r\,\hat y_{r,j},\ \pm 0.05\,\tau_{\lim}\Big)$$

The learned ripple peaks at 2–4% of the limit, so the clamp only catches a learner that went wrong. If it is active, the gate is closed.

## 7. Algorithm (one RT cycle)

1. Read $q_{r,j}$, $\tau_{\text{drive},j}$, the reference $\dot q_{\text{ref},j}$, $\ddot q_{\text{ref},j}$, and $\tau_{\text{ff,sent}}$, $\hat y_{\text{sent}}$ of the matching frame. Differentiate the unwrapped $q_r$ to get $\dot q_{r,j}$.
2. Update the load filter: $\tau_j = \mathrm{LP}_{0.5\,\text{Hz}}(\tau_{\text{drive}})_j$.
3. Find the load interval $\tau^{(g)} \le \tau_j < \tau^{(g+1)}$, giving hat values $h$ and $1-h$ (held outside the grid).
4. **Learn**, if the actuator may learn (section 5):
   1. Compute the harmonics $g_b$ at the measured $q_{r,j}$.
   2. Compute $y_j = \tau_{\text{drive},j} - \tau_{\text{ff,sent},j} + \hat y_{\text{sent},j}$ and $e_j = y_j - \tilde U_j\theta_j - b_j$.
   3. Open the gate for orders with $r|\dot q_{\text{ref},j}|/2\pi \in [f_{\min}, f_{\max}]$, count $n_{\text{active},j}$, and compute $w_j$. If no order is open, stop here.
   4. Update the active entries: $\Theta_b^{(g)} \mathrel{+}= w_j\,e_j\,h\,g_b$ and $\Theta_b^{(g+1)} \mathrel{+}= w_j\,e_j\,(1-h)\,g_b$ for the gated-in $b$.
   5. Update the bias: $b_{j+1} = b_j + e_j\,T_s/T_b$.
5. **Compensate** (every mode, also at standstill):
   1. Compute the harmonics at the predicted angle $q_{r,j} + \dot q_{r,j} T_d$.
   2. Predict each order's $\hat y_{r,j}$ from the current $\theta$ (only $2 n_b$ multiply-adds in total), fade with $\alpha_r$, sum and clamp.
   3. Add the result to the feedforward and remember it as $\hat y_{\text{sent}}$ for the frame.

## 8. Parameters

| parameter | meaning | value |
|---|---|---|
| orders $r$ | ripple orders per mechanical rotor revolution | 20, 36, 40 (axes 1–4); 14, 24, 28 (wrist) |
| $n_p$ | number of load grid points | 15 |
| spread | sinh spacing of the grid | 3 |
| load filter | 2nd-order low pass of $\tau_{\text{drive}}$ | 0.5 Hz |
| $T_c$ | learning time scale, gives $\mu$ (local settling about $3T_c/8$) | 30 s |
| $T_b$ | bias time constant | 0.5 s |
| $\epsilon$ | regularization of the normalization | 1e-6 |
| $f_{\min}$ | lower end of the learning band | 1 Hz |
| $f_{\max}$ | upper end of the learning band, per actuator | 3 / 4 / 10 / 10 Hz, wrist 10 Hz |
| acceleration gate | $\lvert\ddot q_{\text{ref}}\rvert \le k\,\lvert\dot q_{\text{ref}}\rvert$ | $k = 0.5$ |
| $T_d$ | command-to-torque delay (lead) | 4 ms |
| $f_{\text{fade,start}}$, $f_{\text{fade,end}}$ | fade-out of the compensation | about 25 Hz, 50 Hz |
| clamp | limit of the compensation | 5% of $\tau_{\lim}$ |

## 9. Checks during commissioning

Log the learned amplitude $\sqrt{a^2 + b^2}$ for each order (from its cos/sin weights) together with the residual at that order.

- **Residual falls and amplitude settles:** working.
- **Amplitude grows while the residual doesn't fall:** the phase of $P$ is past 90° at these frequencies. Either narrow the band for that order, or rotate the order's update by $-\angle M(j r\dot q_r)$, where $M$ is computed from the known PID, $\hat J$ and the delay (G-ILC with $L = \Gamma M^\top w$).
- **Grid resolution:** if neighbouring grid points learn very different values, the load grid is too coarse there.
