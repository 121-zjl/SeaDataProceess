function PC_result = PC(Para,Beam_Data,PulseNum)
%这个程序用于对DBF输出的回波进行脉冲压缩
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%函数名   PC_13
%输入参数 SysPara：   系统参数
%         Beam_Data： 13个波束数据数据
%输出参数  PC_result
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% B=SysPara.B;         %带宽2MHz/1M/500K可选
% fs=SysPara.fs;       %采样率3.25MHz
% T=SysPara.Tp;        %脉宽75us
% K=B/T;               %调频率
% 
% t_LFM=-T/2:1/fs:T/2;
% LFM_Num=length(t_LFM);
% 
FFTLength = Para.Frame_Length;
% 
% % win = chebwin(LFM_Num,100);
% win = hamming(LFM_Num);
% 
% LFM_ref=exp(-j*pi*K*t_LFM.^2);
% 
% LFM_ref_win=LFM_ref.*win.';%注意这里是先对参考信号本身进行时域加窗
% LFM_fft_win=fft(LFM_ref_win,FFTLength); %加窗的匹配函数
% % LFM_fft=fft(LFM_ref,FFTLength);         %不加窗的匹配函数
% LFM_fft_win_Mat=repmat(LFM_fft_win,SysPara.PulseNum,1);%变成M行N列的系数矩阵
PC_result=zeros(Para.Beam_Num,Para.Frame_Length,PulseNum);
LFM_fft_win_Mat=Para.PCMatchMat.';
% LFM_fft_win_Mat=PCMatchMat.';
  
for beam_id=1:1:Para.Beam_Num
    beam_current=squeeze(Beam_Data(beam_id,:,:));
    beam_current=beam_current.';
    beam_current_fft=fft(beam_current,FFTLength);
    PC_result(beam_id,:,:)=ifft(beam_current_fft.*LFM_fft_win_Mat);
end