# Speaker notes

One section per page of the final presentation PDF (38 pages, section dividers included). The same notes are in the PowerPoint (Project_Presentation_FINAL.pptx) and in speaker_notes.pdf; if you edit them here, regenerate both.

## Page 1: Title
- Introduce yourself and the course.
- One sentence: "How large a time step can a traffic simulator take, and what does it cost in accuracy and stability?"

## Page 2: Introduction (section)
- Start with why the time step matters for traffic simulation.

## Page 3: The time step is a modeling choice
- "Every traffic simulator is secretly an ODE solver, and the step size is a choice that changes the model."

## Page 4: Why simulators want large steps and explicit updates
- "Simulators want big steps and parallel updates, and parallel means explicit."

## Page 5: What [1] did, and what this project adds
- "The reference paper answered the accuracy question for explicit methods. I add stability and an implicit method. For time, the stability part compares explicit vs implicit only."

## Page 6: Car-following model: IDM (1/2)
- One lane, fixed order; vehicle 0 is the leader, its motion is given. Followers react only to the car in front.
- The gap s_i is measured from the front bumper of car i to the back of car i−1; Δv_i > 0 means car i is closing in.
- Each car gives two ODEs: x_i' = v_i and v_i' = f(s_i, v_i, Δv_i). Car i's equation uses car i−1's position and speed, so the platoon is one coupled system, coupled front to back only.

## Page 7: Car-following model: IDM (2/2)
- The parameter values used everywhere: in particular T = 1.5 s, the desired time gap (1.5 seconds of following distance).
- Point at the IDM line, then each term: (v/v0)^4 stops acceleration near the desired speed; (s*/s)^2 brakes when the gap is smaller than wanted.
- The desired gap s* grows with speed (vT) and when closing in (the Δv term), so a driver closing in fast brakes earlier.

## Page 8: Five time-integration methods (1/2)
- Per car: forward Euler and ballistic use the slope at the start of the step; ballistic adds h²/2 times the acceleration to the position update.
- Backward Euler uses the slope at the end of the step, f^{n+1}, which depends on the unknown new state: an equation to solve (Newton) each step.
- Explicit methods compute every car from the old state, so all cars can be updated at once; backward Euler is solved car by car from front to back.

## Page 9: Five time-integration methods (2/2)
- Heun and RK4 work on the whole state y = (x, v); each stage k is one evaluation of the model, with the leader taken at that stage's time.
- Heun: a forward Euler trial step, then the average of the two slopes.
- RK4: four slopes (start, two at the midpoint, end), weighted 1, 2, 2, 1.

## Page 10: Accuracy (section)
- A simulation is only useful if its trajectories are close to what the model actually says.
- Every step adds a small error that depends on h. The question: how much error does each method make, and how fast does it shrink as h gets smaller?
- First predict it with Taylor series, then measure it in Experiment 1 and compare.

## Page 11: Local error: forward vs backward Euler
- Start from the exact Taylor series of the speed over one step: the h² term has coefficient 1/2.
- Forward Euler uses the slope at the start: no h² term at all, so it is off by h²/2 v''.
- Backward Euler uses the slope at the end. Expanding that slope (the new state is only O(h²) off) gives h² v'': coefficient 1 instead of 1/2, off by −h²/2 v''.
- Same size, opposite sign: forward Euler lags behind, backward Euler overshoots. Both have local error O(h²).

## Page 12: Heun and RK4, and from local to global error
- Heun averages the slope at the start and the slope at a forward Euler prediction; the average gets the h²/2 term right, so the local error is O(h³).
- RK4: state it, no derivation. Its four slopes match the Taylor series through h⁴, so its local error is O(h⁵).
- Global error: D/h steps, each adding a local error; the errors add up (no blow-up while the method is stable).
- Local O(h^{p+1}) gives global O(h^p): forward and backward Euler order 1, Heun order 2, RK4 order 4. These are the four orders Experiment 1 tests.

## Page 13: Expected orders
- Summary table: halving h divides the error by 2^p.
- Ballistic changes only the position update; its speed update is forward Euler's, so it stays order 1.
- RK4: state that it is order 4; no derivation.
- Key message: implicit does not mean more accurate.

## Page 14: Experiment 1: convergence and cost
- Two leaders: a smooth speed dip (speed stays positive) and a brake to a full stop, wait, restart.
- Smooth speed dip: check whether the methods achieve their expected orders under smooth conditions.
- Brake, stop, wait, restart: check whether stopping and restarting (the non-smooth changes) affect the observed order.
- 50 followers for 120 s, six step sizes, each half the previous one.
- Error: average speed error of each car over the observation times, then the worst car.
- No exact solution, so compare to a very fine RK4 run; halving its step checks that its own error is negligible.

## Page 15: Results: convergence
- Left panel (smooth leader): straight lines on log-log axes; the slope is the order. All five methods sit on their expected slopes.
- Right panel (brake-stop): forward Euler, ballistic, Heun and backward Euler keep their orders. RK4 drops to about first order.
- The orders in the table come from the two finest steps; RK4 on brake-stop wobbles between step pairs (0.97–1.62).

## Page 16: Why only RK4 drops on brake-stop
- Model the error as two terms: the method's own C h^p and a first-order term K h from the stop events.
- Stop events: the leader's acceleration jumps, and the stopping rule clamps speeds at 0. A step that crosses such a kink loses accuracy for every method.
- For first-order methods K h is just part of their normal error. Heun's C h² is still larger at our steps. Only RK4's C h⁴ is so small that K h takes over.
- "Weakest link": the roughest part of the problem decides the order of the best method. Say "most likely": this is the explanation the data supports, not a proof.

## Page 17: Results: cost
- Cost unit: one IDM acceleration evaluation for one car. Forward Euler and ballistic use 1 per step, Heun 2, RK4 4, backward Euler 1 plus one per Newton iteration.
- Cost = evaluations per step divided by h (per follower per simulated second): a small step costs more.
- Same errors, now against work. Lower left = less error for less work.
- RK4 is the cheapest way to get accuracy on the smooth problem; backward Euler is the most expensive (Newton iterations, first order).
- Transition: if backward Euler is the worst on accuracy per cost, why use it? Stability.

## Page 18: Stability (section)
- Accuracy asks how close we are; stability asks whether a small error dies out or blows up.

## Page 19: Stability: the question
- "Equilibrium means the follower matches the leader's speed at its preferred gap, so nothing changes. A car cuts in. The real model brings it back. The question is whether the simulation does too, and up to what step size."

## Page 20: How to Measure Stability
- "The obvious way to find the largest stable step is brute force: run the simulation with bigger and bigger steps until it blows up. That is slow, and it only tells us about the cases we actually ran."
- "Instead, I'll use the update equations of each method to predict h_max directly, with no simulation. That also tells us whether a limit exists at all: we'll see that the explicit methods have one and backward Euler doesn't."
- "Then I test the prediction against simulation in a simple cut-in test."

## Page 21: How fast does the nudge change?
- "Every method works with rates of change, so I need how fast the gap error and speed error change. The gap error is easy: −u. The speed error changes at whatever the IDM says."

## Page 22: Linearize → the Jacobian J
- "For a small nudge I replace the IDM by its first-order Taylor expansion. The three derivatives are sensitivities. Writing it as a matrix gives J: how fast each error changes per unit of each error."

## Page 23: Using the eigenvalues of J: does the nudge fade or grow?
- "I don't need to solve the system: each nudge pattern grows or fades like e^{λt}, and only the real part of λ matters."
- "For the IDM, the eigenvalues have negative real part, so the model always brings the car back to equilibrium."
- If asked why: "For real eigenvalues, their sum is g < 0 and their product is f_s > 0, so both are negative. For complex ones, the real part is g/2 < 0."

## Page 24: What one step of each method does to the nudge
- "Plugging the same equation into forward Euler gives I + hJ; into backward Euler, (I − hJ)⁻¹. Their eigenvalues come straight from λ, so I solve for λ once and check |μ| < 1 for any h."

## Page 25: Ballistic: redo the eigenvalues for every h
- The h²/2 term in the position update adds a matrix that is not built from J, so M(h) is not a function of J alone.
- Its eigenvectors change with h: we need a new characteristic polynomial (trace and determinant of M(h)) for every h.
- No shortcut: for ballistic we compute the eigenvalues of M(h) directly for each h. (Full derivation in the backup.)

## Page 26: How we find hmax
- "J only needs the IDM parameters and the equilibrium speed, so no simulation is involved. For each speed I build J once, then for each method I increase the step until one of the step matrix's eigenvalues reaches size one. That's the predicted limit."

## Page 27: Predicted step limits (T = 1.5 s)
- "Here's the result for every speed. The limit is tightest near standstill: 1.60 s for forward Euler and 1.48 s for ballistic. Backward Euler has no limit."

## Page 28: Experiment 2: cut-in test
- "That's the prediction. Now let's simulate and see whether a nudge really fades below h_max and grows above it."
- Why: before trusting the prediction in a real scenario, test it where the linear theory applies exactly.
- Setup: one follower behind a leader at constant speed; a car cuts in 1 cm too close.
- For each of five speeds, bisect on h to find where the nudge stops fading and starts to grow; compare with the predicted h_max.

## Page 29: Experiment 2: results (T = 1.5 s)
- At 5 m/s: forward Euler and ballistic at 0.9 h_max settle back; at 1.1 h_max the gap error zigzags and grows.
- Backward Euler at twice forward Euler's limit still settles.
- All 10 cases (5 speeds, 2 methods) agree with the prediction within 0.17% (next slide).

## Page 30: Experiment 2: predicted vs observed (T = 1.5 s)
- Every point sits on the diagonal: the linear prediction is the real limit, within 0.17%.
- Backward Euler always damps the nudge (25 of 25 runs, up to 10x forward Euler's limit), but at h = 46.9 s it shrinks it by 0.110 per step where the exact solution shrinks it by 2.9e-4: stable, not accurate.

## Page 31: Experiment 2: stable is not accurate (T = 1.5 s, v_eq = 5 m/s)
- "After the cut-in the follower brakes a little, the gap reopens, and it returns to equilibrium within about 15 seconds. That is the reference."
- "Small steps reproduce it. Just below their limit, forward Euler's dip is 3.5 times too deep and it keeps oscillating; ballistic 2.6 times. Backward Euler never goes unstable, but at large steps it shrinks the dip to as little as a quarter."
- "So stable does not mean accurate. This is one car behind one leader; testing a whole platoon is future work."

## Page 32: Experiment 2: stable is not accurate (numbers)
- The table behind the previous slide: dip divided by the true dip.
- At h = 0.2 s all three are within 5% of the true dip. At large but stable steps, the explicit methods overshoot (3.5x, 2.6x) and backward Euler undershoots (0.24 to 0.63).

## Page 33: Conclusions (section)
- Pull the two threads together: accuracy and stability.

## Page 34: Conclusions
- Accuracy: on smooth motion every method shows its predicted order (1, 1, 2, 4, 1); stop events add a first-order error that limits high-order methods such as RK4.
- Stability, explicit vs implicit: explicit methods are stable only below h_max, which the linearized model predicts (the cut-in test matched it within 0.17%). Implicit backward Euler is stable at every step, at the cost of Newton iterations, but stable does not mean accurate.
- Takeaway: for a simulator, choose the largest step that is below h_max and keeps the speed error under a chosen tolerance. That is the fastest run we can trust.
- Future work: study the stability in a platoon of many cars.

## Page 35: References
- [1] is the main source for the model and the integration schemes; [2] for stiff methods and A-stability.
- Point to the repository: one script, RUNME.py, regenerates every figure and number.

## Page 36: Backup (section)
- Backup slides, only if asked.

## Page 37: Backup: safeguarded Newton for backward Euler
- Scalar equation per car, solved front to back; plain Newton unless a step leaves the bracket, then bisection.
- Start from the forward Euler prediction; stop when the change is below 1e-10, at most 20 iterations.

## Page 38: Backup: ballistic step matrix
- For the nudge, y' = −u and u' = f_s y + g u, so y'' = −(f_s y + g u).
- Ballistic adds h²/2 times y'' to the gap update; the speed update is forward Euler's.
- So M_ball(h) = I + hJ + (h²/2)·[[−f_s, −g], [0, 0]]. The extra matrix is not a power of J, so the eigenvalues of M_ball(h) must be recomputed for every h; stable when both have size below 1.
