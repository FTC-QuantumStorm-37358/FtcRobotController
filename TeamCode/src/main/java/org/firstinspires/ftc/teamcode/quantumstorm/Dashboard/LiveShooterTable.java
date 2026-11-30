package org.firstinspires.ftc.teamcode.quantumstorm.Dashboard;

import java.io.IOException;
import java.util.concurrent.*;

/** Publish whole valid curves immediately; debounce disk writes off the motor-control thread. */
public final class LiveShooterTable implements AutoCloseable {
    private volatile ShooterTableCurve active;
    private final ShooterTableStore store;
    private final ScheduledExecutorService writer=Executors.newSingleThreadScheduledExecutor(r->{
        Thread thread=new Thread(r,"Shooter table save");thread.setDaemon(true);return thread;
    });
    private ScheduledFuture<?> pending;
    private volatile String validationError="", storageError="";
    private long revision, savedRevision=-1;

    public LiveShooterTable(ShooterTableCurve defaults,ShooterTableStore store){
        active=defaults;this.store=store;
        if(store!=null)try{
            ShooterTableCurve loaded=store.load();
            if(loaded!=null){active=loaded;savedRevision=0;}
            else scheduleSave();
        }catch(IOException failure){storageError=failure.getMessage();}
    }
    public ShooterTableCurve curve(){return active;}
    public synchronized void accept(double[] values){
        if(active.matches(values)){validationError="";return;}
        final ShooterTableCurve candidate;
        try{candidate=new ShooterTableCurve(values);}
        catch(IllegalArgumentException bad){validationError=bad.getMessage()+"; using last valid table";return;}
        active=candidate;revision++;validationError="";
        if(store!=null)scheduleSave();
    }
    private synchronized void scheduleSave(){
        if(pending!=null)pending.cancel(false);
        final ShooterTableCurve snapshot=active;final long generation=revision;
        pending=writer.schedule(()->save(snapshot,generation),750,TimeUnit.MILLISECONDS);
    }
    private void save(ShooterTableCurve snapshot,long generation){
        try{store.save(snapshot);synchronized(this){savedRevision=generation;storageError="";}}
        catch(IOException failure){storageError="SAVE FAILED: "+failure.getMessage();}
    }
    /** Explicit save/export barrier, also useful for deterministic persistence checks. */
    public synchronized Future<?> flush(){
        if(pending!=null)pending.cancel(false);
        final ShooterTableCurve snapshot=active;final long generation=revision;
        return writer.submit(()->{if(store!=null)save(snapshot,generation);});
    }
    public synchronized String status(){
        String state=store==null?"Not initialized for persistence":savedRevision==revision?"SAVED":"Save pending";
        return state+(validationError.isEmpty()?"":" | "+validationError)+(storageError.isEmpty()?"":" | "+storageError);
    }
    @Override public void close(){writer.shutdown();}
}
