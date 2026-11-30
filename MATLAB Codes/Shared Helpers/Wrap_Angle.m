function a = Wrap_Angle(a)
%WRAP_ANGLE  Wrap angles to [-pi, pi).
    a = mod(a + pi, 2*pi) - pi;
end
