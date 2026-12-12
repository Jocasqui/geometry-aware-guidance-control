function c=ga_config(mode)
% Exploratory configuration: physical mass model and acceptance thresholds
% MUST be independently calibrated before claiming paper reproduction.
if nargin==0, mode="smoke"; end
mode=string(mode); assert(any(mode==["smoke","race"]));
c=struct(); c.mode=mode;
c.lb=[.100 .100 65 65 .060 .040 .018];
c.ub=[.150 .150 90 90 .120 .085 .040];
c.baselineDesign=[.140 .140 90 90 .090 .060 .028];
c.motorMass=.038; c.armDensity=.105; c.centralMass=.096;
c.massModelLabel="PROVISIONAL_RODS_POINT_MOTORS_BOX";
c.propDiameter=.127; c.propClearance=.003;
c.Ilo=[.0014 .0012 .0027]; c.Ihi=[.003 .0021 .0042];
c.inertiaMargin=.02; c.hoverReserve=.8; c.maxMixerCondition=30;
c.motorPermutation=[]; % derived from the actual dictionary positions in ga_session
c.actuatorTau=.060538; % provisional test value; ga_session replaces with Act_Tp1
c.controllerPolicy="FIXED_WEIGHTS"; % alternatively FIXED_GAINS; separate experiments
c.pqrMax=[8;8;4]; c.Qrate=diag([120 120 250]);
c.Rscale=[1;6;80]; c.Qang=diag([60 60 .4]); c.Rang=2*diag([1 1 .01]);
c.tiltLimit=deg2rad(75); c.sampleStep=.01; c.altitude=.5;
c.straight=2; c.radius=.6; c.nominalSpeed=1; c.duration=35;
c.arcSegments=8; c.gateRadius=.35;
c.maxTrackRMS=.45; c.maxTrackPeak=1.0; c.maxAltitudeError=.8;
c.maxClipFraction=.30;
c.objectiveIndex=[1 2 3 5]; c.objectiveSign=[-1 -1 1 1];
% All six indices recorded; peak acceleration and pitch diagnostic by default.
c.seeds=[23 61]; c.population=24; c.generations=6; c.divisions=40;
if mode=="race"
    c.straight=50; c.radius=2.5; c.nominalSpeed=12; c.duration=50;
    c.arcSegments=12; c.gateRadius=.6;
    c.maxTrackRMS=1; c.maxTrackPeak=2; c.maxAltitudeError=1;
    c.population=80; c.generations=30; c.divisions=100;
end
end
