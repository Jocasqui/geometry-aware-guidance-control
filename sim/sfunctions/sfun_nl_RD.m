function sfun_nl_RD(block)
  setup(block);

function setup(block)
  block.NumInputPorts = 2;
  block.NumOutputPorts = 1;
  block.InputPort(1).Dimensions = 9;
  block.InputPort(1).DatatypeID = 0;
  block.InputPort(1).Complexity = 'Real';
  block.InputPort(1).DirectFeedthrough = true;
  block.InputPort(2).Dimensions = 4;
  block.InputPort(2).DatatypeID = 0;
  block.InputPort(2).Complexity = 'Real';
  block.InputPort(2).DirectFeedthrough = true;
  block.OutputPort(1).Dimensions = 9;
  block.OutputPort(1).DatatypeID = 0;
  block.OutputPort(1).Complexity = 'Real';
  block.NumContStates = 0;
  block.NumDworks = 0;
  block.SampleTimes = [-1 0];
  block.RegBlockMethod('Outputs', @Outputs);

function Outputs(block)
  X=block.InputPort(1).Data;
  T=block.InputPort(2).Data;
  % Use the owning model, not the current Simulink selection.
  mdl=bdroot(block.BlockHandle);
  P=Simulink.data.evalinGlobal(mdl,'P');
  block.OutputPort(1).Data=NonlinearModel2_core(X,T,P);
