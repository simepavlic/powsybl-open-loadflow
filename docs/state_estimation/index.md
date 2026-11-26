# State estimation

An AC weighted least squares state estimator built on the same network model, equation
terms and linear algebra the load flow uses.

The code is experimental and has no provider. It exists to show which parts of this
repository a state estimator reuses, ahead of the module split described in
[#1525](https://github.com/powsybl/powsybl-open-loadflow/pull/1525).

## Relationship to the PowSyBl Core API

PowSyBl Core has a solver-agnostic `state-estimation-api` module since
[powsybl-core#4144](https://github.com/powsybl/powsybl-core/pull/4144). It defines three
operations behind one provider, `analyseObservability`, `estimate` and `detectBadData`,
along with the parameters and results they exchange.

The types here are already shaped after that API. What is missing is the provider itself:
`@AutoService` and `ServiceLoader` need the real interface on the classpath, and the module
first ships with Core 7.5.0, while this repository builds against 7.4.0. Once it builds against
a Core release that carries the module, `WlsStateEstimator` becomes the engine behind a
`StateEstimationProvider` with no change to the types below.

| Here | In the API |
|---|---|
| `WlsParameters`, holding the tolerance, the iteration cap and the two safeguards of the iteration | an `Extension<StateEstimationParameters>` contributed by this provider, since none of them changes what the answer means |
| `LfMeasurement`, a reading keyed on the `AcEquationType` of what it measures | built from the IIDM measurement extensions a network already carries |
| `WlsResult`, already shaped after `ComponentResult` and carrying `BusResult` and `BranchResult` in IIDM units | one entry in `StateEstimationResult.getComponentResults()`, with its bus and branch results merged into the network-wide lists. `ComponentResult` names one reference bus, and a component estimated as several islands has one per island, which `WlsResult.getReferenceBusIds()` and `LfObservability.Island` carry |
| `WlsResult.Status` and `getStatusText()` | `ComponentResult.Status` and its own status text, with the same four values so nothing is translated. `ComponentResult` has one status, and a component estimated as several islands has one per island as well, in `WlsResult.getIslandResults()` |
| the standard deviations on `WlsResult.BusResult` | `StateEstimationResult.QuantityAccuracy`, for `Quantity.VOLTAGE`. The accuracy of an estimated flow needs the same propagation applied to a branch term and is not reported yet |
| `WlsResult.MeasurementResult`, one per reading that took part, carrying the position of that reading, its residual, its normalized residual and the IIDM measurements it came from | `StateEstimationResult.MeasurementResult`, which names a reading by `getMeasurementId()`, and the input a `BadDataResult` is decided from |
| `LfObservability`, from `ObservabilityAnalysis`: islands with a status and their buses, the branches left unobservable, and per reading whether it is relevant and whether it can be spared | `ObservabilityResult`. An island maps onto `ObservableIsland` as it is. The per reading answers are what `ElementObservability` and `QuantityRedundancy` are filled from, once readings are traced back to the IIDM equipment they were taken on |
| `UnobservablePolicy`, an argument of `WlsStateEstimator.estimate` | `StateEstimationParameters.UnobservablePolicy`, with the same three values |
| nothing yet | `BadDataResult` itself: the residuals are reported, the test that acts on them is not |

## What is implemented

Voltage magnitude, active and reactive injection, and active and reactive flow measurements,
each at a bus or at one side of a branch, alongside current magnitude. Gauss-Newton
iteration on the normal equations, from a flat start unless another is asked for.
`WlsStateEstimator.init` takes a `VoltageInitializer`, so the load flow's own starts apply
unchanged: uniform values, the voltages the network already holds, or a DC load flow. One angle
per observable island is held fixed as the reference, and it gets no column in the gain
matrix. A fully observable synchronous component is one island, counted from the reference bus
the load flow would use. A branch open at one end still carries its own charging, and a reading at its connected
end is modeled with the load flow's open-branch terms. One without shunt admittance carries
nothing, so a current reading at its connected end cannot move the state and stays whole in its
residual.

The measurement model is an `EquationSystem` keyed on `AcEquationType`, holding one equation
per measured quantity, built out of this repository's existing AC flow terms. The
measurement Jacobian comes from a `JacobianMatrix` over that system, so the estimator and
the load flow differentiate a network with the same code they interpret it with. Every
matrix is created through the `MatrixFactory` the estimator is given, and the default is
`SparseMatrixFactory`.

## The solver

`WlsStateEstimator` builds the measurement model and reports the result. The minimization
itself sits behind `WlsSolver`, which the estimator gets from a `WlsSolverFactory`, the way
the AC load flow gets its Newton-Raphson, Newton-Krylov or fast decoupled solver from an
`AcSolverFactory`. `GaussNewtonFactory` is the default and the only implementation so far.

A solver works on a `WlsProblem`: the readings, their weights, the unknowns, the residuals at
the current state, and `W^(1/2) H^T` over the unknowns, which is the one matrix every
formulation of the normal equations starts from. What a solver does with that matrix is its
own business. `GaussNewton` hands it to a `GainFactorization`, and `LuGainFactorization` forms
`G` and decomposes it by LU. A different factorization, such as a sparse Cholesky one working
from the scaled Jacobian, is another `GainFactorization` given to `GaussNewtonFactory`. An
algorithm that iterates differently, such as Levenberg-Marquardt, is another `WlsSolver`.

The accuracy of an estimate is worked out with the factorization of the solver that produced
it, through `WlsSolver.factorizeGain`, so the two never disagree about the linear algebra.

Two safeguards of the iteration are settings of `WlsParameters`, with pandapower's values as
defaults:

- the first iteration leaves current magnitude readings out. The derivative of a current
  magnitude is undefined where the current is zero, which is where a flat start puts every
  branch without a shunt admittance. The other readings therefore have to determine the state
  on their own, as they do for pandapower;
- a step whose largest component exceeds 0.35, per unit or radians, is scaled down to it. The
  direction is kept, so an iteration started far from the answer does not overshoot into
  divergence.

## Observability

`ObservabilityAnalysis` says which part of a network a set of readings determines, from where
the readings are. It uses no value and solves nothing, so it answers before an estimation runs
and whether or not one would converge.

Active power readings are taken to settle angles, and reactive power and voltage readings to
settle magnitudes. Each of the two is the same question: a flow relates the two ends of its
branch, an injection relates its bus to all of its neighbors, and a part of the network is
observable when a tree of its branches can be vouched for by measured quantities, each used
once. A flow can only vouch for its own branch and an injection for any one branch at its
bus. This is the condition of Krumpholz, Clements and Davis (*Power System Observability: A
Practical Algorithm Using Network Topology*, IEEE Trans. PAS-99(4), 1980). The largest such
forest is the intersection of a graphic and a partition matroid, and `MeasurementForest`
grows it along shortest augmenting paths. For magnitudes a voltage reading ties its bus to a
ground node, and only a tree holding that node is determined.

A branch between two trees is unobservable. An injection at either of its ends then says
nothing about one island alone, so it is left out and the forests are grown again, until no
branch is lost. What remains are islands that are each observable from the readings inside
them, which is what estimating them one by one needs.

`LfObservability` reports:

- the islands, `OBSERVABLE` or `NON_OBSERVABLE`, with their buses. Buses that are not
  observable are grouped by connectivity, so a stretch of network without readings is one
  island. `BORDER`, the third status of the Core API, is not produced;
- for each observable island, the bus its angles are counted from: the network's reference
  bus where the island holds it, otherwise the first bus of the island;
- the branches left unobservable, inside an island that is not observable or between two;
- per reading, whether an estimate of the islands uses it, and whether its island would stay
  observable without it. A reading that cannot be spared is critical. That part costs one
  search per measured quantity, so `ObservabilityAnalysis.analyse` works it out only when
  asked to, and an estimate does not ask.

Three things a full AC model would add are left out: a current magnitude, the shunt
admittance of branches and buses, which ties magnitudes to a level only weakly so that an
island needs a voltage reading, and a reading at the connected end of a branch open at the
other. The analysis can therefore call a part unobservable, or a reading critical, that an
estimation still resolves, and not the reverse where the branch parameters are in general
position. In exact arithmetic a reading the gain matrix finds critical after an estimate is
critical by placement too. The estimate reports a redundancy below
`WlsStateEstimator.MINIMUM_TESTABLE_REDUNDANCY` as none, so in practice it can call critical
a reading the placement can spare.

The island search is tested against the rank of the linearized measurement model with random
branch parameters, on 3,000 random networks.

`WlsStateEstimator.estimate` takes an `UnobservablePolicy` for a network that is not fully
observable:

- `THROW` refuses;
- `SKIP_COMPONENT` ends `UNOBSERVABLE` and estimates nothing;
- `ESTIMATE_OBSERVABLE_ISLANDS`, the default, estimates every observable island. The
  readings relevant to an island take part in its estimate, one of its angles is held fixed,
  and the voltages of every other bus stay out of the unknowns. The islands share no unknown
  and no reading, so each is solved on its own, with a step limit and a convergence test of
  its own. An island whose iteration diverges does not keep the others from being estimated.

The result covers the islands that hold a state: their buses, the branches with both ends in
one of them, and the readings that took part. Angles compare inside an island and not across
two. `WlsResult.getObservability()` returns the analysis whatever the status.

## How a run can end

`WlsResult.Status` carries the four values of `ComponentResult.Status` in the Core API.
`ESTIMATED` means the iteration met the tolerance. The other three are distinguished rather
than lumped together, because they call for different things from whoever reads them:

- `UNOBSERVABLE` when the readings leave the state undetermined. That is settled from where
  the readings are, before anything is solved: nothing of the network is observable, or only a
  part is and the policy was not to estimate a part. The status text then says how many buses
  and islands the readings determine. A gain matrix that cannot be decomposed although the
  placement is sound ends the same way, and the text says the cause is numerical;
- `FAILED` when the weighted sum of squared residuals grows in two successive iterations.
  Gauss-Newton on a non-linear model can overshoot once and recover, so a single worse
  iteration says nothing, but a run walking away from the answer is worth stopping and worth
  telling apart from one that merely ran slowly. A derivative, a residual or a state update
  that is not a finite number ends the run the same way;
- `DID_NOT_CONVERGE` when the iteration cap arrives with the fit still improving. The state
  is reported where the iteration stopped. Its accuracy survives that, since it follows from
  where the meters are rather than from how far the iteration got.

Each observable island ends in one of these four ways, and `WlsResult.getIslandResults()`
lists them. An island holds a state when it ended `ESTIMATED` or `DID_NOT_CONVERGE`, and the
bus, branch and measurement results cover those islands. An island that ended `UNOBSERVABLE`
or `FAILED` is left out of the results, and its buses are put back to the state the run
started from.

The status of the run follows from the islands that hold a state: `DID_NOT_CONVERGE` when
one of them reached the cap, `ESTIMATED` otherwise. The status text then says how many
islands gave no estimate and why the largest of them did not. Where no island holds a state,
the run takes the status and the text of its largest island, and the result lists are empty.
A fully observable synchronous component is one island, so its run ends as that island did.

`getStatusText()` is empty for a run in which every island was estimated or stopped at the
cap.

## What is not supported yet

- Estimating a part the placement analysis calls unobservable. The estimate follows the
  analysis, which is the cautious one of the two: a network without a voltage reading, or
  two areas tied by current magnitudes only, is not solved although the full model might
  resolve it. None of the three policies tries the numerical solve regardless;
- An accuracy per island. The islands are iterated separately, and the standard deviations
  and normalized residuals then come from one factorization of the gain matrix over all
  islands that hold a state. Where that factorization fails, no island gets an accuracy;
- Writing the observability onto the IIDM observability extensions, which the Core API leaves
  to a later step as well;
- A branch without impedance as the load flow carries it, through the flow across it as an
  unknown of its own. A branch enters the gain matrix with its admittance squared, so the
  estimator refuses a network holding one below `WlsStateEstimator.MINIMUM_BRANCH_IMPEDANCE`,
  1e-6 per unit, and names it. Loading the network with `LfNetworkParameters.setMinImpedance`
  and that threshold gives such a branch the smallest impedance the estimate still resolves. On
  the IEEE 14 bus network with one line emptied of its impedance and carrying 186 MW, that
  recovers the voltages to 1e-7 per unit. It covers the occasional line, not a network loaded at
  breaker level: a four substation network loaded with its eleven switches already diverged at
  1e-7 and cost 4e-6 per unit of accuracy at 1e-6. A node-breaker network is estimated through
  its bus view;
- A current magnitude reading on a closed branch that carries no current at the estimated
  state. Its derivative is as undefined there as at a flat start, and the run ends `FAILED`.

## What the estimate comes with

Beyond the state itself, each run reports what the measurement configuration allows:

- the standard deviation of every estimated bus voltage and angle, which is the diagonal of
  the inverse of the gain matrix. It follows from where the meters are and how precise each
  one is, and not at all from what they read;
- per reading, the residual against the estimate, the share of its own variance that
  residual kept, and the residual divided by its own standard deviation. That last one is
  what a bad data detection compares against a threshold, and the share is what tells a
  reading whose error would show up from one the estimate reproduces no matter what it says;
- the identifiers of the IIDM measurements each reading was built from, which is how the
  Core API names a reading and therefore how a bad data result names a culprit. There can be
  several, where device readings were summed into a bus injection or where two meters on one
  quantity were merged;
- the weighted sum of squared residuals and the readings in excess of the unknowns, which
  are the two arguments of a chi-square test.

The inverse of the gain matrix is never formed. A variance is one
triangular solve against an already factorized gain matrix, which costs a solve per unknown
and a solve per measured quantity once the iteration has converged. The gain matrix itself is
reachable through `getGainMatrix()` for anything that needs more than that.

## What it reuses, and what it does not

Reused as published API: the AC flow terms and `AcEquationType` of `ac.equations`,
`EquationSystem`, `JacobianMatrix`, `Variable`, `VariableSet` and `StateVector` from
`equations`, `LfNetwork` and its elements, `Networks` for loading and terminal lookup,
`PerUnit`, and `Matrix` with its factories for every piece of linear algebra.

Three things had to give before the equation system could carry a measurement model.
[#1559](https://github.com/powsybl/powsybl-open-loadflow/pull/1559) did two of them.
`JacobianMatrix` used to refuse a non-square system outright, although only its LU
decomposition needs one, and a measurement Jacobian is taller than it is wide. And the branch
power control equations shared one equation type across both ends, so the two sides of a
branch could not be two measured quantities. The third is here: `AcEquationType` gained
`BRANCH_TARGET_I1` and `BRANCH_TARGET_I2`, because the load flow builds current magnitude
terms but hangs them off the branch as `Evaluable`s rather than keying an equation on them,
so a current reading had no type to be held under. None of the three is specific to state
estimation.

What is assembled here rather than taken from the load flow is the gain matrix `G = H^T W H`.
`JacobianMatrix` keeps a factorization of itself, which is the right thing for a load flow
and the wrong one here, because what gets solved repeatedly is `G`, not `H`. Since `W` is
diagonal, its square root folds into both factors, so `G` is one `Matrix.times` of a scaled
copy of `H` with that copy's own transpose. The scaled copy is rebuilt each iteration rather
than refilled, because a dense matrix iterates the values that are not zero rather than the
structure holding them, and a derivative that is exactly zero at a flat start stops being one
a step later.

`MeasurementAggregator` sorts equipment by how `LfNetwork` carries it, which is not always how
IIDM classes it. A static var compensator is a generator there, so its reading sums into the bus
injection like any other device's. So does the reading at the AC terminal of an AC/DC converter,
which is no injection in IIDM, and nothing on its DC side is estimated. A shunt compensator sits in the network admittance, so the
injection equation already holds its term and its reading is left out. A boundary line is an
injection in IIDM and a branch in `LfNetwork`, alone or as half of a tie line, so its reading is
a branch flow.

A bus with no device injects nothing, and by default that enters as a zero-valued reading with
a small standard deviation. The star bus of a three winding transformer is such a bus by
construction, and it is the one pandapower always treats this way.

Two meters reading the same quantity at the same place share an equation and a row of `H`,
and differ in what they read and how far each is trusted. `MeasurementAggregator` merges them
by inverse variance before that point, which is what pandapower does and what keeps the two
implementations comparable, and `DuplicateMeasurementPolicy` can be set to keep both instead.
Either way each reading keeps its own residual, and a merged one names every meter behind it.
