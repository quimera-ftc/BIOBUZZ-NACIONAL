package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterREADY_TOL;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterkP;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterkS;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.shooterkV;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Shooter2 {

    CRServo flow;
    public DcMotorEx shooter;
    public Servo blocker;
    private double potenciaUpdate;
    private double alvoTps = 0;
    private double medidoTps = 0;
    private boolean encoderOff = false, isOn = false;
    public boolean isShooting = false, isLocked = true, nectar = false;
    //-- GnHk28 has left the Commits

    public Shooter2(HardwareMap hardwareMap, Intake intake) {


        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        blocker = hardwareMap.get(Servo.class, "blocker");


        shooter.setDirection(DcMotorEx.Direction.REVERSE);


        shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);


        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);


    }
    public boolean isOn() {
        return alvoTps > 0;
    }

    public void blocking() {
        blocker.setPosition(1);
    }
    public void notBlocking() {
        blocker.setPosition(0);
    }

    //metodo p shootar no telop

    public void setAlvo(double tps) {
        notBlocking();
        alvoTps = tps;

        isShooting = tps > 0;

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

    public boolean isEncoderOff() {
        return encoderOff;
    }

    public double getMedidoTps() {
        return medidoTps;
    }


    //-------------------------metodos testes--------------------------------

    public void telemetriaTeste(Telemetry telemetry) { //isso aqui a gnt anota pors testes ok
        telemetry.addData("alvoTPS: ", alvoTps);
        telemetry.addData("potencia que ta indo pros motores: ", potenciaUpdate);
        telemetry.addLine("-------------------------------");
        telemetry.addData("Alvo", "%.0f", alvoTps);
        telemetry.addData("Medido", "%.0f", getMedidoTps());
        telemetry.addData("Pronto", atSpeed());
        telemetry.addData("Encoder off", isEncoderOff());
    }

}
