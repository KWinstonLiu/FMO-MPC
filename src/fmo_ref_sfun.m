function fmo_ref_sfun(block)
% Level-2 source. No input, timed preview[148] out.
fmo_ports(block,[],148,false);
block.RegBlockMethod('Outputs',@outputs);
end

function outputs(block)
k = fmo_sample(block.CurrentTime);
block.OutputPort(1).Data = fmo_reference(k);
end
