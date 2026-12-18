package org.firstinspires.ftc.teamcode.robot.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterREADY_TOL;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterkP;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterkS;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterkV;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Shooter2 {

    public DcMotorEx shooter;
    ServoBlocker blocker;
    Intake intake;
    ElapsedTime timer = new ElapsedTime();
    private double potenciaUpdate;
    private double alvoTps = 0;
    private double medidoTps = 0;
    private boolean encoderOff = false;
    public boolean isIntakeTop = false;
    public boolean isShooting = false;
    //-- GnHk28 has left the Commits

    public Shooter2(HardwareMap hardwareMap, Intake intake) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        blocker = new ServoBlocker(hardwareMap);

        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        this.intake = intake;
    }
    public boolean isOn() {
        return alvoTps > 0;
    }
    //metodo p shootar no telop

    public void setAlvo(double tps) {
        intake.shooting(true);
        alvoTps = tps;
        isShooting = tps > 0;
    }

    public void stop() {
        intake.shooting(false);
        setAlvo(0);
    }

    public void update() {
        medidoTps = readVelocity();
        double pedido;
        if (alvoTps <= 0) {
            pedido = 0;
        } else {
            double ff = shooterkS + shooterkV * alvoTps; //potencia q se pa vai ser
            double fb = shooterkP * (alvoTps - medidoTps); //correção do erro usando o p proporcional
            pedido = Range.clip((ff + fb), 0, 1);
        }

        potenciaUpdate = pedido;
        shooter.setPower(potenciaUpdate);

        if(!isShooting) {
            timer.reset();
        }
    }
    public boolean atSpeed() {
        return alvoTps > 0 && Math.abs(alvoTps - medidoTps) < shooterREADY_TOL;
    }

    private double readVelocity() {
        double velo = shooter.getVelocity();

        double max = (velo);
        double min = (velo);

        encoderOff = max > 200 && (max - min) > 0.15 * max;

        return encoderOff ? max :(max + min) / 2.0;
    }
    public Command shootPP(){
        return sequential(
                intake.intakeon(),
                waitMs(1200),
                intake.intakeStop()
        );
    }
    public boolean isEncoderOff() {
        return encoderOff;
    }

    public double getMedidoTps() {
        return medidoTps;
    }

    public boolean verifyShoot() {
        if (getMedidoTps() > 600 && timer.milliseconds() > 1300) {
            return true;
        } else {
            return false;
        }
    }


    //-------------------------metodos testes--------------------------------

    public void telemetriaTeste(Telemetry telemetry) {
        telemetry.addData("alvoTPS: ", alvoTps);
        telemetry.addData("potencia que ta indo pros motores: ", potenciaUpdate);
        telemetry.addLine("-------------------------------");
        telemetry.addData("Alvo", "%.0f", alvoTps);
        telemetry.addData("Medido", "%.0f", getMedidoTps());
        telemetry.addData("Pronto", atSpeed());
        telemetry.addData("Encoder off", isEncoderOff());
    }

}
