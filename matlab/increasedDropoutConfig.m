function config=increasedDropoutConfig()
% Robustness case: 20% random dropout; all other sensor settings nominal.
config=controls.RFIDConfig('dropoutProbability',0.20);
end
