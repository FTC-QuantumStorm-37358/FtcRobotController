package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import java.io.*;
import java.nio.charset.StandardCharsets;

/** Versioned, human-readable calibration file. Replacement stays on the same filesystem. */
public final class ShooterTableStore {
    private final File file;
    private final Gson gson=new GsonBuilder().setPrettyPrinting().create();
    private static final class Saved {
        int version;
        int[] distanceInches;
        double[] rpmMultipliers;
        String javaDefaults;
    }
    public ShooterTableStore(File file){this.file=file;}
    public String path(){return file.getAbsolutePath();}
    public ShooterTableCurve load() throws IOException {
        if(!file.exists())return null;
        try(Reader in=new InputStreamReader(new FileInputStream(file),StandardCharsets.UTF_8)){
            Saved saved=gson.fromJson(in,Saved.class);
            if(saved==null||saved.version!=1||saved.distanceInches==null||saved.distanceInches.length!=ShooterTableCurve.COUNT)
                throw new IllegalArgumentException("Invalid table schema/version");
            for(int i=0;i<ShooterTableCurve.COUNT;i++)if(saved.distanceInches[i]!=ShooterTableCurve.distance(i))
                throw new IllegalArgumentException("Distances must be 30, 35, ... 80 inches");
            return new ShooterTableCurve(saved.rpmMultipliers);
        }catch(RuntimeException failure){throw new IOException("Invalid saved shooter table: "+failure.getMessage(),failure);}
    }
    public void save(ShooterTableCurve curve) throws IOException {
        File parent=file.getParentFile();
        if(!parent.isDirectory()&&!parent.mkdirs())throw new IOException("Cannot create "+parent);
        Saved saved=new Saved();saved.version=1;saved.distanceInches=new int[ShooterTableCurve.COUNT];
        for(int i=0;i<ShooterTableCurve.COUNT;i++)saved.distanceInches[i]=ShooterTableCurve.distance(i);
        saved.rpmMultipliers=curve.values();saved.javaDefaults=curve.javaDefaults();
        byte[] bytes=gson.toJson(saved).getBytes(StandardCharsets.UTF_8);
        File temp=new File(parent,file.getName()+".tmp");
        try{
            try(FileOutputStream out=new FileOutputStream(temp)){out.write(bytes);out.getFD().sync();}
            // Android/Linux rename replaces the destination atomically; never delete the good file first.
            if(!temp.renameTo(file))throw new IOException("Could not replace "+file);
        }finally{if(temp.exists())temp.delete();}
    }
}
