function config=increasedRSSINoiseConfig()
% Robustness case: RSSI noise sigma = 4 dB; all other sensor settings nominal.
config=controls.RFIDConfig('rssiStdDev',4);
end
