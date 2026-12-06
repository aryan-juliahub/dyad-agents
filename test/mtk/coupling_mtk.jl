using ModelingToolkit, OrdinaryDiffEqDefault, DyadAgents, Test
using ModelingToolkit: t_nounits as t, D_nounits as D

@testset "coupling: MTKPhysics on a pure ModelingToolkit model" begin
    # x relaxes to the input u with τ = 10 s; y integrates u
    @parameters u = 0.0 τ = 10.0
    @variables x(t) = 0.0 y(t) = 0.0 z(t)
    @named m = System([D(x) ~ (u - x) / τ, D(y) ~ u, z ~ 2x], t)
    sys = mtkcompile(m)
    phys = MTKPhysics(sys; inputs = Dict("u" => sys.u), readbacks = Dict("x" => sys.x, "y" => sys.y, "z" => sys.z),
                      tspan = (0.0, 1000.0), alg = DefaultODEAlgorithm(), abstol = 1e-10, reltol = 1e-10)
    net = bottleneck_network()
    sim = QSim(net, Population())
    seen = Dict{String,Any}[]
    spec = CouplingSpec(inputs = [CouplingInput("u", (s, a, b) -> a < 100 ? 2.0 : 0.0)],
                        readbacks = [CouplingReadback(k, (s, v, t) -> nothing) for k in ("x", "y", "z")])
    c = run_cosim!(Cosim(sim, spec; Δt = 50), phys; until = 200)
    x = cosim_series(c.log, "x"); y = cosim_series(c.log, "y"); z = cosim_series(c.log, "z")
    @test c.log.t == [0.0, 50.0, 100.0, 150.0]
    # u = 2 on [0, 100), then 0: x = 2(1 - e^{-t/10}) then decays
    @test x ≈ [0.0, 2(1 - exp(-5)), 2(1 - exp(-10)), 2(1 - exp(-10)) * exp(-5)] rtol = 1e-6
    @test z ≈ 2 .* x
    @test y ≈ [0.0, 100.0, 200.0, 200.0] rtol = 1e-8
    @test physics_read(phys)["y"] ≈ 200.0 rtol = 1e-8
    @test_throws KeyError physics_write!(phys, Dict("nope" => 1.0))
end
