


package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import java.io.*;
import java.util.Locale;

@TeleOp(name="Launcher Burst Test", group="Testing")
public class LauncherBurstTest extends LinearOpMode {
    // Match physical directions to your verified robot before running.
    final DcMotorSimple.Direction[] direction={DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.REVERSE};
    final double[] target={3005,3350
    }, closed={.25,.75}, ks={.582829,1.106051}, kv={.002221290,.002038235};
    final int[] on={25,150}, off={20,10}, intervals={335,333,300,250,200,150,500,750,1000,1250,1500,1750,2000}, durations={100,150,200,250,300,350,400,450,50,550,560,750,1000};
    final String[] names={"pollen","nectar"}, modes={"Fixed interval","RPM recovery","Continuous gate","Single ball"};
    final DcMotorEx[] motor=new DcMotorEx[2]; final Servo[] gate=new Servo[2];
    int s=0, mode=0, intervalIndex=0, durationIndex=0, trial=0, wheels=1, count=0;
    boolean preboost=false, boost=false, opened=false, abort=false;
    String fault=""; PrintWriter raw, events, summary; File folder;
    long epoch=System.nanoTime(); double lastUi=0;
    double now(){return (System.nanoTime()-epoch)/1e6;}
    double rpm(){return Math.abs(motor[s].getVelocity())*60.0/28.0;}
    double volts(){double v=Double.POSITIVE_INFINITY;for(VoltageSensor x:hardwareMap.voltageSensor){double a=x.getVoltage();if(a>0&&Double.isFinite(a))v=Math.min(v,a);}return v;}
    void safe(){for(DcMotorEx m:motor)if(m!=null)m.setPower(0);for(int i=0;i<2;i++)if(gate[i]!=null)gate[i].setPosition(closed[i]);opened=false;boost=false;}
    boolean active(){return opModeIsActive()&&!abort;}
    void fail(String msg){fault=msg;abort=true;safe();}
    boolean check(double r,double v){if(!opModeIsActive()||gamepad1.y){fail("Stopped by operator");return false;}if(!Double.isFinite(r)||r>=4000||!Double.isFinite(v)||v<8){fail("RPM or voltage safety limit");return false;}return true;}
    double power(double r,double v,boolean assist){double e=target[s]-r;if(e>=on[s])boost=true;if(e<=off[s])boost=false;if(e<=-50){boost=false;return 0;}return boost||assist?1:Range.clip((ks[s]+kv[s]*target[s])/v,0,1);}
    void sample(String phase,double t,double r,double v,boolean assist){double p=power(r,v,assist);motor[s].setPower(p);double a=Double.NaN;try{a=motor[s].getCurrent(CurrentUnit.AMPS);}catch(Exception ignored){}raw.printf(Locale.US,"%d,%s,%s,%.3f,%.3f,%.2f,%.2f,%.5f,%.3f,%.3f,%b,%b,%b%n",trial,names[s],phase,now(),t,target[s],r,p,v,a,opened,boost,assist);if(now()-lastUi>150){lastUi=now();telemetry.addData("Trial",trial);telemetry.addData("Shooter",names[s]);telemetry.addData("Phase",phase);telemetry.addData("RPM",r);telemetry.addData("Power",p);telemetry.addData("Gate",opened?"OPEN":"CLOSED");telemetry.addLine("Y aborts");telemetry.update();}}
    void gateCommand(boolean open,double t,int shot,double r){gate[s].setPosition(open?.50:closed[s]);opened=open;events.printf(Locale.US,"%d,%s,%d,%s,%.3f,%.2f%n",trial,names[s],shot,open?"open":"close",t,r);}
    PrintWriter writer(String name)throws IOException{return new PrintWriter(new BufferedWriter(new FileWriter(new File(folder,name))));}
    void flush(){raw.flush();events.flush();summary.flush();if(raw.checkError()||events.checkError()||summary.checkError())fail("CSV write failed");}
    void release(){while(active()&&(gamepad1.a||gamepad1.b||gamepad1.x||gamepad1.dpad_up||gamepad1.dpad_down||gamepad1.dpad_left||gamepad1.dpad_right||gamepad1.left_bumper||gamepad1.right_bumper||gamepad1.left_stick_button||gamepad1.right_stick_button)){if(gamepad1.y)fail("Stopped by operator");sleep(20);}}
    boolean coast(){safe();double start=now();while(active()&&(Math.abs(motor[0].getVelocity())*60/28>100||Math.abs(motor[1].getVelocity())*60/28>100)){if(gamepad1.y||now()-start>12000){fail("Coast timeout or stop");return false;}sleep(20);}return active();}
    boolean menu(){if(!coast())return false;release();while(active()){
        telemetry.addLine("LOAD ONLY WHEN WHEELS STOP. Keep hands clear before A.");telemetry.addData("Shooter (Dpad left/right)",names[s]);telemetry.addData("Mode (X)",modes[mode]);telemetry.addData("Interval (Dpad up/down)",intervals[intervalIndex]);telemetry.addData("Gate ms (LB/RB)",durations[durationIndex]);telemetry.addData("Assist (left stick click)",preboost);telemetry.addData("Wheel count label (right stick click)",wheels);telemetry.addData("Load balls",mode==3?1:4);if(mode==0&&durations[durationIndex]+40>intervals[intervalIndex])telemetry.addLine("Invalid: need at least 40 ms closed between pulses");telemetry.addLine("A run | B finish | Y abort");telemetry.update();
        if(gamepad1.y){fail("Stopped by operator");return false;}if(gamepad1.b)return false;
        if(gamepad1.a){if(mode!=0||durations[durationIndex]+40<=intervals[intervalIndex]){release();return active();}}
        else if(gamepad1.dpad_left||gamepad1.dpad_right)s=1-s;
        else if(gamepad1.x)mode=(mode+1)%modes.length;
        else if(gamepad1.dpad_up)intervalIndex=(intervalIndex+1)%intervals.length;
        else if(gamepad1.dpad_down)intervalIndex=(intervalIndex+intervals.length-1)%intervals.length;
        else if(gamepad1.right_bumper)durationIndex=(durationIndex+1)%durations.length;
        else if(gamepad1.left_bumper)durationIndex=(durationIndex+durations.length-1)%durations.length;
        else if(gamepad1.left_stick_button)preboost=!preboost;
        else if(gamepad1.right_stick_button)wheels=3-wheels;
        release();sleep(30);
    }return false;}
    int confirm(int max){if(!coast())return -1;count=0;release();while(active()){telemetry.addData("Actual balls launched",count);telemetry.addLine("Dpad up/down to count; A confirms; Y aborts");telemetry.update();if(gamepad1.y){fail("Stopped by operator");return -1;}if(gamepad1.a){release();return count;}if(gamepad1.dpad_up)count=Math.min(max,count+1);if(gamepad1.dpad_down)count=Math.max(0,count-1);release();sleep(30);}return -1;}
    void runTrial(){trial++;int requested=mode==3?1:4, commands=mode==2?1:requested, fired=0;double start=now(),readySince=-1;
        while(active()){double t=now()-start,r=rpm(),v=volts();if(!check(r,v))return;sample("spinup",t,r,v,false);if(Math.abs(r-target[s])<=50){if(readySince<0)readySince=now();if(now()-readySince>=100)break;}else readySince=-1;if(t>8000){fail("Spinup timeout");return;}sleep(10);}
        if(!active())return;double gateMs=mode==2?1000:durations[durationIndex], interval=intervals[intervalIndex];double burstStart=now(), lastOpen=-1,lastClose=-1,firstOpen=-1,min=Double.POSITIVE_INFINITY,pre=Double.NaN, recovery=-1, recoveredSince=-1;String status="complete";
        // Fixed interval deliberately does not inhibit ordinary RPM dips. Recovery mode waits for speed and minimum closed time.
        while(active()){double t=now()-burstStart,r=rpm(),v=volts();if(!check(r,v))break;min=Math.min(min,r);
            if(opened&&t-lastOpen>=gateMs){gateCommand(false,t,fired,r);lastClose=t;}
            boolean due=fired==0||(mode==0?t-lastOpen>=interval:mode==1?t-lastClose>=40&&Math.abs(r-target[s])<=50&&t-lastOpen>=350:false);
            if(!opened&&fired<commands&&due){if(fired==0){firstOpen=t;pre=r;}fired++;lastOpen=t;gateCommand(true,t,fired,r);}
            boolean assist=preboost&&lastOpen>=0&&t-lastOpen<=400; // boost during estimated ball transit, still cut above overspeed
            sample("burst",t,r,v,assist);
            if(fired==commands&&!opened){if(t-lastOpen>=400&&Math.abs(r-target[s])<=50){if(recoveredSince<0)recoveredSince=t;if(t-recoveredSince>=100){recovery=recoveredSince-lastOpen;break;}}else recoveredSince=-1;if(t-lastOpen>3000){status="post_recovery_timeout";break;}}
            if(fired<commands&&lastOpen>=0&&t-lastOpen>3000){status="next_shot_timeout";break;}if(t>15000){status="burst_timeout";break;}sleep(10);
        }
        if(opened)gateCommand(false,now()-burstStart,fired,rpm());safe();flush();int actual=active()?confirm(requested):-1;
        summary.printf(Locale.US,"%d,%s,%s,%d,%d,%.0f,%d,%b,%d,%d,%d,%.2f,%.2f,%.3f,%.3f,%s%n",trial,names[s],modes[mode],wheels,(int)interval,gateMs,requested,preboost,commands,fired,actual,pre,min,fired>0?lastOpen-firstOpen:-1,recovery,abort?"aborted":status);flush();
    }
    @Override public void runOpMode(){try{
        motor[0]=hardwareMap.get(DcMotorEx.class,"launcher_p");motor[1]=hardwareMap.get(DcMotorEx.class,"launcher_n");gate[0]=hardwareMap.get(Servo.class,"pollen_servo");gate[1]=hardwareMap.get(Servo.class,"nectar_servo");
        for(int i=0;i<2;i++){motor[i].setPower(0);motor[i].setDirection(direction[i]);motor[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);motor[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);gate[i].setDirection(Servo.Direction.FORWARD);}safe();
        folder=new File(AppUtil.FIRST_FOLDER,"LauncherBurstTests/run_"+System.currentTimeMillis());if(!folder.mkdirs())throw new IOException("Cannot create folder");raw=writer("raw.csv");events=writer("events.csv");summary=writer("summary.csv");
        raw.println("trial,shooter,phase,session_ms,phase_ms,target_rpm,rpm,power,battery_v,current_a,gate_open,boost,assist");events.println("trial,shooter,gate_cycle,command,burst_ms,rpm");summary.println("trial,shooter,mode,wheels_label,requested_interval_ms,gate_open_ms,balls_requested,assist,cycles_requested,cycles_commanded,balls_confirmed,first_open_rpm,min_rpm,first_to_last_open_ms,final_recovery_from_last_open_ms,status");flush();
        telemetry.addLine("Verify directions and gate positions EMPTY first. Guard wheels.");telemetry.addData("Logs",folder);telemetry.update();waitForStart();while(active()&&menu())runTrial();
    }catch(Exception e){fail(e.toString());}finally{safe();if(raw!=null)raw.close();if(events!=null)events.close();if(summary!=null)summary.close();}
        while(opModeIsActive()){telemetry.addLine(fault.isEmpty()?"Finished":fault);telemetry.addData("Logs",folder);telemetry.addLine("Press STOP to exit");telemetry.update();sleep(100);}
    }
}

