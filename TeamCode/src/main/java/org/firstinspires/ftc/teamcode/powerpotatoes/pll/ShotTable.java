package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** Empirical release-point range -> motor RPM. Never extrapolate. */
public final class ShotTable {
    public static final class Shot {
        public final double frontRpm, rearRpm;
        Shot(double f, double r) { frontRpm=f; rearRpm=r; }
    }
    private final double[][] rows;
    public ShotTable(double[][] measuredRows) {
        if(measuredRows.length<2) throw new IllegalArgumentException("Need two or more measured rows");
        rows=new double[measuredRows.length][3];
        double last=-1;
        for(int i=0;i<rows.length;i++) {
            if(measuredRows[i].length!=3) throw new IllegalArgumentException("range, front RPM, rear RPM");
            for(int j=0;j<3;j++) {
                double v=measuredRows[i][j];
                if(!Double.isFinite(v)||v<=0) throw new IllegalArgumentException("Positive finite values required");
                rows[i][j]=v;
            }
            if(rows[i][0]<=last) throw new IllegalArgumentException("Strictly increasing ranges");
            last=rows[i][0];
        }
    }
    public Shot at(double metres) {
        if(!Double.isFinite(metres)||metres<rows[0][0]||metres>rows[rows.length-1][0]) return null;
        for(int i=1;i<rows.length;i++) if(metres<=rows[i][0]) {
            double t=(metres-rows[i-1][0])/(rows[i][0]-rows[i-1][0]);
            return new Shot(rows[i-1][1]+t*(rows[i][1]-rows[i-1][1]),
                            rows[i-1][2]+t*(rows[i][2]-rows[i-1][2]));
        }
        return null;
    }
}
